/*
 * NODE B - Motion + Ultrasonic  (I2C secondary, address 0x08)
 * CS 362 animatronic desk lamp - 4-joint arm
 *
 * Servos: pan D9 (turntable), shoulder D4 (swings arm forward/back), elbow D11, wrist D5 (tilts head)
 * HC-SR04: TRIG D2, ECHO D3 (unused)
 * Servo power comes from the MB102 (5 V), NOT from the Arduino. Tie all grounds together.
 *
 * I2C packets
 *   A -> B (6 bytes): [cmd, pan, shoulder, elbow, wrist, speed 1..10]
 *   B -> A (6 bytes): [done, pan, shoulder, elbow, wrist, distanceCm (255 = no echo)]
 */
#include <Wire.h>
#include <Servo.h>

#define I2C_ADDR 0x08
#define ACTIVE_JOINTS 4   // bring-up order: 1 = pan only, 2 = + shoulder, 3 = + elbow, 4 = all (unused joints are simply not driven)
#define ENABLE_SERVOS 1   // set 0 to test sensing and behavior with no servos connected (sonar and I2C still work)
#define NAX 4
const uint8_t PIN_PAN = 9, PIN_SHOULDER = 4, PIN_ELBOW = 11, PIN_WRIST = 5;
const uint8_t PIN_TRIG = 2, PIN_ECHO = 3;

// Keep limits away from the physical end stops so a servo never stalls (stalls cause brownouts).
const uint8_t LO[NAX]   = {30, 40, 40, 40};
const uint8_t HI[NAX]   = {150, 140, 150, 140};
const uint8_t HOME[NAX] = {90, 90, 90, 90};
// Flip a sign to -1 if that joint moves the wrong way once the arm is built.
const int8_t BACK_SIGN = -1;   // shoulder: positive offset = arm leans back / down
const int8_t FOLD_SIGN = 1;    // elbow: positive offset = arm folds in
const int8_t DOWN_SIGN = -1;   // wrist: positive offset = head tips down
#define BACK(x) ((int8_t)(BACK_SIGN * (x)))
#define FOLD(x) ((int8_t)(FOLD_SIGN * (x)))
#define DOWN(x) ((int8_t)(DOWN_SIGN * (x)))

// command ids (same list is in Node A)
#define CMD_IDLE_SWAY 0
#define CMD_GO_TO     1
#define CMD_LOOK_AT   2
#define CMD_NOD       3
#define CMD_SHAKE     4
#define CMD_FLINCH    5
#define CMD_HIDE      6
#define CMD_PEEK      7
#define CMD_WIGGLE    8
#define CMD_SLEEP     9

struct Step { int8_t d[NAX]; uint16_t ms; };   // offsets from the base pose: pan, shoulder, elbow, wrist
void startGesture(const Step* steps, uint8_t len);
const Step G_NOD[]    = {{{0,0,0,25},180},{{0,0,0,-25},180},{{0,0,0,20},180},{{0,0,0,-20},180},{{0,0,0,0},200}};
const Step G_SHAKE[]  = {{{12,0,0,0},160},{{-12,0,0,0},160},{{12,0,0,0},160},{{-12,0,0,0},160},{{0,0,0,0},200}};
const Step G_WIGGLE[] = {{{10,0,8,15},140},{{-10,0,-8,-15},140},{{10,0,8,15},140},{{-10,0,-8,-15},140},{{6,0,5,10},140},{{0,0,0,0},200}};
const Step G_FLINCH[] = {{{0,BACK(25),FOLD(15),-20},100},{{0,BACK(25),FOLD(15),-20},300},{{0,0,0,0},350}};
const Step G_PEEK[]   = {{{0,BACK(25),FOLD(35),DOWN(25)},1100},{{0,BACK(25),FOLD(35),DOWN(25)},500},
                         {{0,BACK(8),FOLD(10),DOWN(8)},800},{{0,0,0,0},500}};

struct Axis {
  Servo s; uint8_t pin; bool detachIdle;
  float cur, tgt; bool attached; unsigned long startAt, idleSince;
};
Axis axes[NAX];   // 0 pan, 1 shoulder, 2 elbow, 3 wrist

int base[NAX] = {90, 90, 90, 90};
uint8_t speedSetting = 4;
bool swayOn = false;

const Step* gSteps = NULL; uint8_t gLen = 0, gIdx = 0; bool gActive = false; unsigned long gStepEnd = 0;

// command queue (written in the I2C interrupt, read in loop)
volatile uint8_t q[4][6]; volatile uint8_t qHead = 0, qTail = 0;
volatile uint8_t statusBuf[6] = {1, 90, 90, 90, 90, 255};

uint8_t distHist[3] = {255, 255, 255}; uint8_t distIdx = 0;
unsigned long lastSonar = 0, lastMotion = 0;

void setTargets(const int t[NAX]) {
  for (uint8_t i = 0; i < NAX; i++) {
    axes[i].tgt = constrain(t[i], LO[i], HI[i]);
    axes[i].startAt = millis() + (unsigned long)i * 15;   // staggered start: no simultaneous current spike
  }
}
void setTargetsOffset(const int8_t off[NAX]) {
  int t[NAX]; for (uint8_t i = 0; i < NAX; i++) t[i] = base[i] + off[i];
  setTargets(t);
}
void applyBase() { setTargets(base); }

void startGesture(const Step* steps, uint8_t len) {
  gSteps = steps; gLen = len; gIdx = 0; gActive = true;
  setTargetsOffset(gSteps[0].d);
  gStepEnd = millis() + gSteps[0].ms;
}

void handleCommand(const uint8_t* p) {
  uint8_t cmd = p[0];
  speedSetting = constrain(p[5], 1, 10);
  int pose[NAX] = {p[1], p[2], p[3], p[4]};
  switch (cmd) {
    case CMD_IDLE_SWAY: for (uint8_t i = 0; i < NAX; i++) base[i] = pose[i]; swayOn = true; gActive = false; applyBase(); break;
    case CMD_GO_TO:
    case CMD_LOOK_AT:   for (uint8_t i = 0; i < NAX; i++) base[i] = pose[i]; swayOn = false; gActive = false; applyBase(); break;
    case CMD_NOD:    swayOn = false; startGesture(G_NOD, 5); break;
    case CMD_SHAKE:  swayOn = false; startGesture(G_SHAKE, 5); break;
    case CMD_WIGGLE: swayOn = false; startGesture(G_WIGGLE, 6); break;
    case CMD_FLINCH: swayOn = false; startGesture(G_FLINCH, 3); break;
    case CMD_PEEK:   swayOn = false; base[1] = HOME[1]; base[2] = HOME[2]; base[3] = HOME[3]; startGesture(G_PEEK, 4); break;
    case CMD_HIDE:   swayOn = false; gActive = false;                       // fold the arm down and tuck the head
                     base[1] = HOME[1] + BACK(35); base[2] = HOME[2] + FOLD(50); base[3] = HOME[3] + DOWN(40); applyBase(); break;
    case CMD_SLEEP:  swayOn = false; gActive = false;                       // droop
                     base[0] = HOME[0]; base[1] = HOME[1] + BACK(20); base[2] = HOME[2] + FOLD(30); base[3] = HOME[3] + DOWN(35); applyBase(); break;
  }
}

void onReceiveEvent(int n) {
  uint8_t buf[6]; uint8_t i = 0;
  while (Wire.available()) { uint8_t b = Wire.read(); if (i < 6) buf[i++] = b; }
  if (i == 6) {
    uint8_t nxt = (qHead + 1) & 3;
    if (nxt != qTail) { for (uint8_t k = 0; k < 6; k++) q[qHead][k] = buf[k]; qHead = nxt; }
  }
}
void onRequestEvent() { Wire.write((const uint8_t*)statusBuf, 6); }

uint8_t readSonar() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long d = pulseIn(PIN_ECHO, HIGH, 8000UL);     // ~1.3 m max, limits blocking to 8 ms
  if (d == 0) return 255;
  unsigned long cm = d / 58;
  return cm > 250 ? 255 : (uint8_t)cm;
}

void updateAxes(unsigned long now) {
  float maxStep = 0.4f + 0.35f * speedSetting;          // degrees per 20 ms frame
  float k = 0.04f + 0.02f * speedSetting;               // easing factor (ease-out)
  for (uint8_t i = 0; i < NAX; i++) {
    Axis &a = axes[i];
    if (now < a.startAt) continue;
    float diff = a.tgt - a.cur;
    if (fabs(diff) < 0.4f) { a.cur = a.tgt; if (a.idleSince == 0) a.idleSince = now; }
    else {
      a.idleSince = 0;
      float step = constrain(diff * k, -maxStep, maxStep);
      if (fabs(step) < 0.15f) step = (diff > 0) ? 0.15f : -0.15f;
      a.cur += step;
    }
#if ENABLE_SERVOS
    if (i < ACTIVE_JOINTS) {
      if (a.idleSince == 0 || !a.detachIdle || (now - a.idleSince) < 800UL) {
        if (!a.attached) { a.s.attach(a.pin); a.attached = true; }
        int angle = (int)(a.cur + 0.5f);
        a.s.write(i == 1 ? 180 - angle : angle);
      } else if (a.attached) { a.s.detach(); a.attached = false; }   // stops buzzing, saves current
    }
#endif
  }
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  uint8_t pins[NAX] = {PIN_PAN, PIN_SHOULDER, PIN_ELBOW, PIN_WRIST};
  bool det[NAX] = {true, false, false, true};    // shoulder and elbow hold the arm up, so they are never detached
  for (uint8_t i = 0; i < NAX; i++) {
    axes[i].pin = pins[i]; axes[i].detachIdle = det[i];
    axes[i].cur = axes[i].tgt = HOME[i]; axes[i].startAt = 0; axes[i].idleSince = 0;
#if ENABLE_SERVOS
    if (i < ACTIVE_JOINTS) {
      axes[i].s.attach(pins[i]); axes[i].attached = true; axes[i].s.write(HOME[i]);
      delay(150);                                 // bring servos up one at a time
    }
#endif
  }
  Wire.begin(I2C_ADDR);
  Wire.onReceive(onReceiveEvent);
  Wire.onRequest(onRequestEvent);
}

void loop() {
  unsigned long now = millis();

  while (qTail != qHead) {                // run queued commands
    uint8_t p[6];
    noInterrupts(); for (uint8_t k = 0; k < 6; k++) p[k] = q[qTail][k]; qTail = (qTail + 1) & 3; interrupts();
    handleCommand(p);
  }

  if (gActive && now >= gStepEnd) {       // advance gesture
    gIdx++;
    if (gIdx >= gLen) { gActive = false; applyBase(); }
    else { setTargetsOffset(gSteps[gIdx].d); gStepEnd = now + gSteps[gIdx].ms; }
  }

  if (swayOn && !gActive) {               // gentle "breathing" sway while idle
    float t = now / 1000.0f;
    int s[NAX] = {base[0] + (int)(6 * sin(t * 0.7f)), base[1] + (int)(2 * sin(t * 0.5f)),
                  base[2] + (int)(3 * sin(t * 0.6f)), base[3] + (int)(5 * sin(t * 0.9f))};
    setTargets(s);
  }

  if (now - lastMotion >= 20) { lastMotion = now; updateAxes(now); }

  if (now - lastSonar >= 60) {            // median of last 3 readings
    lastSonar = now;
    distHist[distIdx] = 255; distIdx = (distIdx + 1) % 3;
    uint8_t a = distHist[0], b = distHist[1], c = distHist[2];
    uint8_t med = max(min(a, b), min(max(a, b), c));
    bool done = !gActive;
    for (uint8_t i = 0; i < NAX; i++) if (fabs(axes[i].cur - axes[i].tgt) > 1.0f) done = false;
    noInterrupts();
    statusBuf[0] = done;
    for (uint8_t i = 0; i < NAX; i++) statusBuf[1 + i] = (uint8_t)(axes[i].cur + 0.5f);
    statusBuf[5] = med;
    interrupts();
  }
}
