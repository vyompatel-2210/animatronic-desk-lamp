/*
 * NODE A - Brain, emotion engine, OLED eyes  (I2C master)
 * CS 362 animatronic desk lamp
 *
 * OLED SSD1306: SDA A4, SCL A5 (via level converter if your module is 3.3 V only)
 * Joystick X A0, Y A1, button D4 (to GND).  Tinkercad: two potentiometers + pushbutton.
 * Arm joints (Node B): pan D9, shoulder D4, elbow D11, wrist D5. Packet A->B: [cmd, pan, shoulder, elbow, wrist, speed]
 * Camera reports arrive on the USB serial port (115200) as text lines:  P,<seen 0/1>,<x -100..100>,<size 0..100>
 * They are sent by vision_bridge/tracker_bridge.py (laptop + ESP32-CAM stream), or typed by hand in Tinkercad.
 *
 * Needs libraries: Adafruit SSD1306, Adafruit GFX (Library Manager).
 * Camera architecture follows the ESP32-CAM -> laptop vision -> serial idea of mmm1712/ESP32-CAM-AI-Object-Tracking.
 */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define USE_JOYSTICK 0      // set 0 if no joystick is wired (floating A0/A1 would otherwise look like stick movement)
#define USE_OLED 1          // set 0 if your Tinkercad has no OLED (state is then printed to Serial)
#define OLED_ADDR 0x3C
#define SCREEN_W 128
#define SCREEN_H 64

const uint8_t ADDR_B = 0x08, ADDR_C = 0x09;
const uint8_t PIN_JOY_X = A0, PIN_JOY_Y = A1, PIN_BTN = 4;
const int8_t PAN_SIGN = 1;      // flip to -1 if the lamp turns away from the person
const int8_t LIFT_SIGN = 1;     // flip if joystick up lowers the arm

// command ids -> Node B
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
// sound ids -> Node C
#define SND_NONE  0
#define SND_CHIRP 1
#define SND_GREET 2
#define SND_GASP  3
#define SND_SAD   4
#define SND_HAPPY 5
#define SND_YAWN  6
#define SND_HMM   7

// emotion states (plain ints so the Arduino prototype generator never trips on a custom type)
#define ST_IDLE     0
#define ST_CURIOUS  1
#define ST_EXCITED  2
#define ST_SHY      3
#define ST_STARTLED 4
#define ST_HAPPY    5
#define ST_SLEEPY   6

#if USE_OLED
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
#endif
bool oledOK = false;

uint8_t state = ST_IDLE, prevState = ST_IDLE; unsigned long stateSince = 0;

// ---- inputs ----
char lineBuf[24]; uint8_t lineLen = 0;
bool camSeen = false; int camX = 0; int camSize = 0; unsigned long lastCamMs = 0, lastSeenMs = 0;
bool bDone = true, nodeBOnline = false, nodeCOnline = false;
bool audioPlaying = false;
uint8_t bDist = 255, cLevel = 0; bool cClapLatched = false;
uint8_t distHist[6] = {255,255,255,255,255,255}; uint8_t distIdx = 0;
bool btnLast = false; unsigned long btnLastMs = 0; bool btnEvent = false;
unsigned long manualUntil = 0, lastJoySent = 0; int lastJoyPan = -1, lastJoyTilt = -1;

// ---- mood / memory ----
uint8_t energy = 60;                 // 0..100, drives animation speed
uint8_t habClap = 0;                 // habituation: repeated claps become boring
uint8_t arrivalCount = 0; bool personWas = false; unsigned long lastArrivalMs = 0, lastLeaveMs = 0;
unsigned long lastActivityMs = 0, lastEnergyMs = 0, lastHabMs = 0, farSince = 0, lastShyEnd = 0;
bool shyEverEnded = false;           // startle cooldown only counts after the first hide
bool returningVisitor = false;
int lastPanSent = 90; unsigned long lastLookMs = 0; uint8_t headTiltDir = 0; unsigned long lastHeadTiltMs = 0;

// ---- eyes ----
float gazeX = 0, gazeY = 0, gazeTX = 0, gazeTY = 0; unsigned long nextGazeMs = 0, nextBlinkMs = 2000, blinkStart = 0;

unsigned long lastPoll = 0, lastFrame = 0;
unsigned long remoteUntil = 0; bool remoteActive = false;   // laptop / phone control pauses the automatic behavior

void enterState(uint8_t s);
void sendMotion(uint8_t cmd, uint8_t pan, uint8_t shoulder, uint8_t elbow, uint8_t wrist, uint8_t spd);
void sendSound(uint8_t id);

// ================= I2C helpers =================
void sendMotion(uint8_t cmd, uint8_t pan, uint8_t shoulder, uint8_t elbow, uint8_t wrist, uint8_t spd) {
  Wire.beginTransmission(ADDR_B);
  Wire.write(cmd); Wire.write(pan); Wire.write(shoulder); Wire.write(elbow); Wire.write(wrist); Wire.write(spd);
  nodeBOnline = (Wire.endTransmission() == 0);
}
void sendSound(uint8_t id) {
  Wire.beginTransmission(ADDR_C); Wire.write(id); Wire.write((uint8_t)200);
  nodeCOnline = (Wire.endTransmission() == 0);
}
void pollNodes() {
  if (Wire.requestFrom(ADDR_B, (uint8_t)6) == 6) {
    bDone = Wire.read(); Wire.read(); Wire.read(); Wire.read(); Wire.read(); bDist = Wire.read(); nodeBOnline = true;
  } else { while (Wire.available()) Wire.read(); nodeBOnline = false; }
  if (Wire.requestFrom(ADDR_C, (uint8_t)3) == 3) {
    audioPlaying = Wire.read() != 0; if (Wire.read()) cClapLatched = true; cLevel = Wire.read(); nodeCOnline = true;
  } else { while (Wire.available()) Wire.read(); nodeCOnline = false; }
  distHist[distIdx] = bDist; distIdx = (distIdx + 1) % 6;      // 6 samples x 50 ms = 300 ms memory
}

// ================= inputs =================
void touchRemote(unsigned long now) { remoteUntil = now + 8000UL; remoteActive = true; lastActivityMs = now; }

bool noiseArmed = true, readyAfterQuiet = false;
unsigned long quietSince = 0;
void activateLamp() {
  noiseArmed = false;
    state = ST_CURIOUS;
    sendMotion(CMD_GO_TO, 90, 96, 90, 96, 3);
    sendSound(8);
    Serial.println(nodeCOnline ? F("Node C acknowledged audio command") : F("Node C missing"));
}
void handleRemote(unsigned long now) {            // control lines from the laptop page: M pose, G gesture, S sound, E emotion, R release
  if (!strcmp(lineBuf, "ARM")) {
    noiseArmed = true;
    cClapLatched = false;
    quietSince = 0;
    readyAfterQuiet = false;
    return;
  }
  if (!strcmp(lineBuf, "ARISE")) {
    activateLamp();
    return;
  }
  if (!strcmp(lineBuf, "STATUS")) {
    Serial.println(F("Node A received STATUS"));
    pollNodes();
    Serial.print(F("Node B ")); Serial.println(nodeBOnline ? F("online") : F("missing"));
    Serial.print(F("Node C ")); Serial.println(nodeCOnline ? F("online") : F("missing"));
    Serial.print(F("Mic level ")); Serial.println(cLevel);
    return;
  }
  char c = lineBuf[0];
  if (c == 'M') {
    int p, s, e, w;
    if (sscanf(lineBuf, "M,%d,%d,%d,%d", &p, &s, &e, &w) == 4) {
      p = constrain(p, 0, 180); s = constrain(s, 0, 180); e = constrain(e, 0, 180); w = constrain(w, 0, 180);
      lastPanSent = p; sendMotion(CMD_GO_TO, p, s, e, w, 5); touchRemote(now);
    }
  } else if (c == 'G') {
    const char* n = lineBuf + 2; uint8_t cmd = 255;
    if (!strcmp(n, "NOD")) cmd = CMD_NOD; else if (!strcmp(n, "SHAKE")) cmd = CMD_SHAKE; else if (!strcmp(n, "WIGGLE")) cmd = CMD_WIGGLE;
    else if (!strcmp(n, "FLINCH")) cmd = CMD_FLINCH; else if (!strcmp(n, "HIDE")) cmd = CMD_HIDE; else if (!strcmp(n, "PEEK")) cmd = CMD_PEEK;
    else if (!strcmp(n, "SLEEP")) cmd = CMD_SLEEP; else if (!strcmp(n, "HOME")) cmd = CMD_GO_TO;
    if (cmd != 255) { sendMotion(cmd, 90, 90, 90, 90, 7); touchRemote(now); }
  } else if (c == 'S') {
    int id; if (sscanf(lineBuf, "S,%d", &id) == 1 && id >= 1 && id <= 9) { sendSound(id); touchRemote(now); }
  } else if (c == 'E') {
    int st; if (sscanf(lineBuf, "E,%d", &st) == 1 && st >= 0 && st <= 6) { enterState(st); touchRemote(now); }
  } else if (c == 'R') { remoteUntil = 0; }
}

void parseLine(unsigned long now) {
  for (char* p = lineBuf; *p; ++p) if (*p >= 'a' && *p <= 'z') *p -= 'a' - 'A';
  if (lineBuf[0] == 'P') {
    int seen, x, size;
    if (sscanf(lineBuf, "P,%d,%d,%d", &seen, &x, &size) == 3) {
      lastCamMs = now; camSeen = (seen != 0); camX = constrain(x, -100, 100); camSize = constrain(size, 0, 100);
      if (camSeen) lastSeenMs = now;
    }
  } else handleRemote(now);
}
void readCamera(unsigned long now) {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (lineLen > 0) { lineBuf[lineLen] = 0; parseLine(now); lineLen = 0; } }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
}
void readButton(unsigned long now) {
  bool pressed = (digitalRead(PIN_BTN) == LOW);
  if (pressed && !btnLast && now - btnLastMs > 40) { btnEvent = true; btnLastMs = now; }
  btnLast = pressed;
}

// ================= emotion engine =================
void enterState(uint8_t s) {
  prevState = state; state = s; stateSince = millis();
  switch (s) {
    case ST_IDLE:     sendMotion(CMD_IDLE_SWAY, 90, 90, 90, 90, 3); break;
    case ST_CURIOUS:  sendMotion(CMD_LOOK_AT, lastPanSent, 90, 90, 90, 5);
                      if (prevState == ST_IDLE || prevState == ST_SLEEPY) { sendSound(SND_CHIRP); }
                      break;
    case ST_EXCITED:  sendMotion(CMD_WIGGLE, 90, 90, 90, 90, 8); sendSound(SND_HAPPY); break;
    case ST_SHY:      sendMotion(CMD_HIDE, lastPanSent, 90, 90, 90, 5); sendSound(SND_SAD); break;
    case ST_STARTLED: sendMotion(CMD_FLINCH, 90, 90, 90, 90, 10); sendSound(SND_GASP); break;
    case ST_HAPPY:    sendMotion(CMD_NOD, 90, 90, 90, 90, 7); sendSound(SND_GREET); break;
    case ST_SLEEPY:   sendMotion(CMD_SLEEP, 90, 90, 90, 90, 2); sendSound(SND_YAWN); break;
  }
#if !USE_OLED
  Serial.print(F("STATE ")); Serial.println(s);
#endif
}

void updateEmotion(unsigned long now) {
  bool cameraAlive = (lastCamMs != 0) && (now - lastCamMs < 2000UL);
  bool person = cameraAlive && (lastSeenMs != 0) && (now - lastSeenMs < 700UL);
  bool distOK = (bDist < 255);

  // slow decays
  if (now - lastEnergyMs > 2000UL) { lastEnergyMs = now; if (energy > 0) energy--; }
  if (now - lastHabMs > 400UL)     { lastHabMs = now;    if (habClap > 0) habClap--; }

  // person arrival / leaving
  bool arrival = false;
  if (person && !personWas) {
    returningVisitor = (arrivalCount > 0) && (now - lastLeaveMs > 3000UL) && (now - lastArrivalMs < 300000UL);
    if (arrivalCount < 250) arrivalCount++;
    lastArrivalMs = now; arrival = true; energy = min(100, energy + 20);
  }
  if (!person && personWas) lastLeaveMs = now;
  personWas = person;

  // sonar: approaching fast?
  uint8_t oldest = distHist[distIdx];
  bool approaching = distOK && oldest < 255 && (int)oldest - (int)bDist >= 15 && bDist < 40;

  // joystick manual override
  int jx = USE_JOYSTICK ? analogRead(PIN_JOY_X) : 512, jy = USE_JOYSTICK ? analogRead(PIN_JOY_Y) : 512;
  bool joyActive = (abs(jx - 512) > 80) || (abs(jy - 512) > 80);
  if (joyActive) manualUntil = now + 4000UL;
  bool clap = cClapLatched; cClapLatched = false;
  bool ev = person || clap || joyActive || btnEvent || (distOK && bDist < 40);
  if (ev) lastActivityMs = now;

  if (btnEvent) { btnEvent = false; enterState(ST_EXCITED); return; }       // demo button always works

  if (remoteActive) {                                                       // laptop / phone is driving
    if (now < remoteUntil) return;
    remoteActive = false; enterState(ST_IDLE);                              // time is up or R received: back to automatic
  }

  if (now < manualUntil) {                                                  // manual control
    if (state != ST_CURIOUS) { state = ST_CURIOUS; stateSince = now; }
    gazeTX = (jx - 512) / 512.0f; gazeTY = (jy - 512) / 512.0f;
    int pan = 90 + PAN_SIGN * map(jx, 0, 1023, -45, 45);
    int tilt = 90 + LIFT_SIGN * map(jy, 0, 1023, -30, 30);
    if (now - lastJoySent > 80 && (abs(pan - lastJoyPan) >= 2 || abs(tilt - lastJoyTilt) >= 2)) {
      lastJoySent = now; lastJoyPan = pan; lastJoyTilt = tilt; lastPanSent = pan;
      sendMotion(CMD_LOOK_AT, pan, tilt, 90, 90, 7);
    }
    return;
  }

  // timed states
  if (state == ST_STARTLED) { if (now - stateSince > 1200UL) { farSince = 0; enterState(ST_SHY); } return; }
  if (state == ST_SHY) {
    if (!distOK || bDist > 40) { if (farSince == 0) farSince = now; } else farSince = 0;
    if ((farSince != 0 && now - farSince > 1500UL) || now - stateSince > 10000UL) {
      lastShyEnd = now; shyEverEnded = true; sendMotion(CMD_PEEK, lastPanSent, 90, 90, 90, 3);
      state = person ? ST_CURIOUS : ST_IDLE; prevState = ST_SHY; stateSince = now;   // peek gesture does the transition
    }
    return;
  }

  // startle (sensor fusion: with a working camera, a close object that is not a person is ignored)
  bool trigger = approaching || (distOK && bDist < 10);
  bool reactClose = trigger && (person || !cameraAlive || bDist < 8) && (!shyEverEnded || now - lastShyEnd > 6000UL);
  if (reactClose) { enterState(ST_STARTLED); return; }

  if (clap) {                                                               // habituation: repeated claps get boring
    if (habClap < 60) {
      habClap += 30; energy = min(100, energy + 25);
      if (state != ST_EXCITED) enterState(ST_EXCITED); else stateSince = now;   // keep excited a bit longer
      return;
    }
    sendSound(SND_HMM);                                                     // "hmm" = I have heard that already
  }

  if (state == ST_EXCITED || state == ST_HAPPY) {
    if (now - stateSince > (state == ST_EXCITED ? 2500UL : 3000UL)) enterState(person ? ST_CURIOUS : ST_IDLE);
    return;
  }

  if (arrival) { enterState(returningVisitor ? ST_HAPPY : ST_CURIOUS); return; }

  if (state != ST_SLEEPY && now - lastActivityMs > 60000UL) { enterState(ST_SLEEPY); return; }
  if (state == ST_SLEEPY) { if (ev) enterState(person ? ST_CURIOUS : ST_IDLE); return; }
  if (state == ST_IDLE && person) { enterState(ST_CURIOUS); return; }
  if (state == ST_CURIOUS && !person && now - stateSince > 1500UL) { enterState(ST_IDLE); return; }

  if (state == ST_CURIOUS && person) {                                      // follow the person
    int pan = constrain(90 + PAN_SIGN * (int)(camX * 0.45f), 45, 135);
    if (now - lastHeadTiltMs > 6000UL) { lastHeadTiltMs = now; headTiltDir ^= 1; }   // curious head tilt
    if (now - lastLookMs > 120UL && abs(pan - lastPanSent) >= 3) {
      lastLookMs = now; lastPanSent = pan;
      sendMotion(CMD_LOOK_AT, pan, 90, 90, headTiltDir ? 70 : 110, 5);
    }
    gazeTX = camX / 100.0f; gazeTY = 0;
  }
}

// ================= eyes =================
void updateGaze(unsigned long now) {
  if (state == ST_IDLE && now >= nextGazeMs) {
    gazeTX = random(-60, 61) / 100.0f; gazeTY = random(-30, 31) / 100.0f; nextGazeMs = now + random(1500, 4000);
  }
  if (state == ST_SHY) { gazeTX = -0.8f; gazeTY = 0.7f; }
  if (state == ST_EXCITED || state == ST_STARTLED || state == ST_SLEEPY || state == ST_HAPPY) { gazeTX = 0; gazeTY = 0; }
  gazeX += (gazeTX - gazeX) * 0.3f; gazeY += (gazeTY - gazeY) * 0.3f;
}

void drawEyes(unsigned long now) {
  if (state == ST_SLEEPY && oledOK) {
    display.clearDisplay();
    display.drawFastHLine(16, 30, 38, WHITE);
    display.drawFastHLine(74, 30, 38, WHITE);
    display.display();
    return;
  }
#if USE_OLED
  if (!oledOK) return;
  display.clearDisplay();
  int w = 44, h = 40, pr = 9, bounce = 0; float lid = 0; bool happy = false;
  switch (state) {
    case ST_CURIOUS:  w = 46; h = 44; pr = 10; break;
    case ST_EXCITED:  w = 48; h = 44; pr = 6; bounce = (int)(3 * sin(now / (60.0f - energy / 4.0f))); break;
    case ST_SHY:      w = 38; h = 30; lid = 0.2f; break;
    case ST_STARTLED: w = 52; h = 50; pr = 4; break;
    case ST_HAPPY:    happy = true; break;
    case ST_SLEEPY:   lid = 0.45f + 0.1f * sin(now / 900.0f); break;
  }
  if (state != ST_SLEEPY && state != ST_HAPPY) {                            // blink
    if (now >= nextBlinkMs) { blinkStart = now; nextBlinkMs = now + random(2200, 5200); }
    unsigned long bt = now - blinkStart;
    if (bt < 180) { float p = bt < 90 ? bt / 90.0f : (180 - bt) / 90.0f; if (p > lid) lid = p; }
  }
  const int cxs[2] = {34, 94}; int cy = 26 + bounce;
  for (uint8_t i = 0; i < 2; i++) {
    int cx = cxs[i];
    if (happy) { display.fillCircle(cx, cy + 4, 17, WHITE); display.fillCircle(cx, cy + 13, 17, BLACK); continue; }
    int top = cy - h / 2;
    display.fillRoundRect(cx - w / 2, top, w, h, 10, WHITE);
    int px = cx + (int)(gazeX * (w / 2 - pr - 3)), py = cy + (int)(gazeY * (h / 2 - pr - 3));
    display.fillCircle(px, py, pr, BLACK);
    int cover = (int)(lid * h);
    if (cover > 0) display.fillRect(cx - w / 2 - 1, top - 1, w + 2, cover + 1, BLACK);
  }
  display.setTextSize(1); display.setTextColor(WHITE); display.setCursor(0, 56);
  switch (state) {
    case ST_IDLE: display.print(F("idle")); break;       case ST_CURIOUS: display.print(F("curious")); break;
    case ST_EXCITED: display.print(F("excited")); break; case ST_SHY: display.print(F("shy")); break;
    case ST_STARTLED: display.print(F("startled")); break; case ST_HAPPY: display.print(F("happy")); break;
    case ST_SLEEPY: display.print(F("sleepy")); break;
  }
  display.setCursor(80, 56);
  display.print((lastCamMs != 0 && now - lastCamMs < 2000UL) ? F("cam ") : F("cam-"));
  display.print(nodeBOnline ? F("B") : F("-")); display.print(nodeCOnline ? F("C") : F("-"));
  display.display();
#endif
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("Node A ready - send STATUS or ARISE"));
  pinMode(PIN_BTN, INPUT_PULLUP);
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);                // never hang if a node is unplugged
#endif
  Wire.setClock(100000);
#if USE_OLED
  Wire.beginTransmission(OLED_ADDR);
  oledOK = Wire.endTransmission() == 0 && display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (oledOK) { display.clearDisplay(); display.display(); }
#endif
  randomSeed(analogRead(A3));
  delay(1500);                                    // let Nodes B and C finish booting
  lastActivityMs = millis();
  state = ST_SLEEPY;
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  unsigned long now = millis();
  readCamera(now);
  readButton(now);
  if (now - lastPoll >= 50) { lastPoll = now; pollNodes(); }
  digitalWrite(LED_BUILTIN, nodeBOnline && nodeCOnline);
  bool heard = cClapLatched || cLevel >= 55;
  cClapLatched = false;
  if (noiseArmed && nodeCOnline && !audioPlaying) {
    if (heard && readyAfterQuiet) activateLamp();
    else if (heard) quietSince = 0;
    else if (!quietSince) quietSince = now;
    else if (now - quietSince >= 350) readyAfterQuiet = true;
  } else { quietSince = 0; readyAfterQuiet = false; }
  if (now - lastFrame >= 40) { lastFrame = now; updateGaze(now); drawEyes(now); }
}
