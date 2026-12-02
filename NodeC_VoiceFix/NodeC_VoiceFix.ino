#include <Wire.h>

#include <stdint.h>
static const uint8_t clip[] = { 128, 129, 131, 132, 134, 135, 136, 138, 139, 140, 141, 143, 144, 145, 145, 146, 147, 148, 148, 149, 149, 150, 150, 150, 150, 150, 150, 150, 149, 149, 148, 148, 147, 146, 145, 145, 144, 143, 141, 140, 139, 138, 136, 135, 134, 132, 131, 129, 128, 127, 125, 124, 122, 121, 120, 118, 117, 116, 115, 113, 112, 111, 111, 110, 109, 108, 108, 107, 107, 106, 106, 106, 106, 106, 106, 106, 107, 107, 108, 108, 109, 110, 111, 111, 112, 113, 115, 116, 117, 118, 120, 121, 122, 124, 125, 127 };


static const uint8_t activation[] = { 128, 129, 131, 132, 134, 135, 136, 138, 139, 140, 141, 143, 144, 145, 145, 146, 147, 148, 148, 149, 149, 150, 150, 150, 150, 150, 150, 150, 149, 149, 148, 148, 147, 146, 145, 145, 144, 143, 141, 140, 139, 138, 136, 135, 134, 132, 131, 129, 128, 127, 125, 124, 122, 121, 120, 118, 117, 116, 115, 113, 112, 111, 111, 110, 109, 108, 108, 107, 107, 106, 106, 106, 106, 106, 106, 106, 107, 107, 108, 108, 109, 110, 111, 111, 112, 113, 115, 116, 117, 118, 120, 121, 122, 124, 125, 127 };
static const size_t activationLength = sizeof(activation);


static const uint8_t music[] = { 128, 129, 131, 132, 134, 135, 136, 138, 139, 140, 141, 143, 144, 145, 145, 146, 147, 148, 148, 149, 149, 150, 150, 150, 150, 150, 150, 150, 149, 149, 148, 148, 147, 146, 145, 145, 144, 143, 141, 140, 139, 138, 136, 135, 134, 132, 131, 129, 128, 127, 125, 124, 122, 121, 120, 118, 117, 116, 115, 113, 112, 111, 111, 110, 109, 108, 108, 107, 107, 106, 106, 106, 106, 106, 106, 106, 107, 107, 108, 108, 109, 110, 111, 111, 112, 113, 115, 116, 117, 118, 120, 121, 122, 124, 125, 127 };
static const size_t musicLength = sizeof(music);


volatile uint8_t pending, playing, micLevel, clap;
unsigned long quietUntil;
void receiveCommand(int count) {
  if (count == 2) {
    pending = Wire.read();
    Wire.read(); // Volume is set with the physical knob.
  }
  while (Wire.available()) Wire.read();
}
void reportStatus() {
  uint8_t report[] = {playing, clap, micLevel};
  Wire.write(report, sizeof(report));
  clap = 0;
}
void playSamples(const uint8_t* samples, size_t count) {
  unsigned long next = micros();
  for (size_t i = 0; i < count; ++i) {
    while ((int32_t)(micros() - next) < 0) {}
    analogWrite(A0, samples[i]);
    next += 80;
  }
  analogWrite(A0, 128);
}
void setup() {
  Serial.begin(115200);
  analogReadResolution(10);
  analogWriteResolution(8);
  analogWrite(A0, 128);
  Wire.begin(0x09);
  Wire.onReceive(receiveCommand);
  Wire.onRequest(reportStatus);
}
// Wait for speech onset. Keep 64 ms of pre-roll in a circular buffer.
static uint8_t samples[9600];
static unsigned firstSample;
void captureWord() {
  const unsigned pre = 512;
  unsigned cursor = 0, captured = 0, total = 0;
  int lo = 1023, hi = 0;
  bool active = false;
  uint32_t next = micros();
  while (total < 80000 || active) {
    while ((int32_t)(micros() - next) < 0) {}
    next += 125;
    int value = analogRead(A1);
    ++total;
    if (active) {
      samples[captured++] = value >> 2;
      if (captured == sizeof(samples)) break;
    } else {
      samples[cursor] = value >> 2;
      cursor = (cursor + 1) % pre;
      lo = min(lo, value);
      hi = max(hi, value);
      if (total % 128 == 0) {
        active = total >= pre && hi - lo >= 55;
        captured = pre;
        lo = 1023;
        hi = 0;
      }
    }
  }
  if (!active) { Serial.println("QUIET"); return; }
  firstSample = cursor;
  Serial.println("READY9600");

}
// USB commands allow a standalone speaker test alongside the I2C command path.
uint8_t readUsbSound() {
  static char line[16];
  static size_t used = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (!used) continue;
      line[used] = 0;
      used = 0;
      if (!strncmp(line, "GET ", 4)) {
        int offset = atoi(line + 4);
        if (offset >= 0 && offset <= 9568 && offset % 32 == 0) {
          // Each indexed reply fits in one small printable line.
          const char digits[] = "0123456789ABCDEF";
          Serial.print(offset);
          Serial.print(' ');
          for (unsigned i = offset; i < (unsigned)offset + 32; ++i) {
            unsigned idx = i < 512 ? (firstSample + i) % 512 : i;
            byte v = samples[idx];
            Serial.print(digits[v >> 4]);
            Serial.print(digits[v & 15]);
          }
          Serial.println();
        }
        continue;
      }
      if (!strcmp(line, "RECORD")) { captureWord(); continue; }
      if (!strcmp(line, "ARISE")) {
        Serial.println("Playing demo cue on A0");
        return 8;
      }
      Serial.println("Type ARISE and press Enter.");
    } else if (used < sizeof(line) - 1) {
      line[used++] = c;
    }
  }
  return 0;
}
void loop() {
  uint8_t usbSound = readUsbSound();
  noInterrupts();
  uint8_t sound = pending;
  pending = 0;
  interrupts();
  if (usbSound) sound = usbSound;
  if (sound) {
    playing = 1;
    if (sound == 8) {
      for (int i = 0; i < 24; ++i) playSamples(activation, sizeof(activation));
      for (int i = 0; i < 36; ++i) playSamples(music, musicLength / 2);
    } else if (sound == 9) {
      for (int i = 0; i < 30; ++i) playSamples(clip, sizeof(clip));
    } else {
      unsigned long next = micros();
      for (int i = 0; i < 2000; ++i) {
        while ((int32_t)(micros() - next) < 0) {}
        analogWrite(A0, (i / (15 - min((int)sound, 7))) % 2 ? 142 : 114);
        next += 80;
      }
      analogWrite(A0, 128);
    }
    playing = 0;
    if (usbSound) Serial.println("Playback finished");
    quietUntil = millis() + 400;
  }
  int low = 1023, high = 0;
  unsigned long start = millis();
  while (millis() - start < 20) {
    int value = analogRead(A1);
    low = min(low, value);
    high = max(high, value);
  }
  micLevel = min(255, high - low);
  if (micLevel > 70 && (int32_t)(millis() - quietUntil) >= 0) {
    clap = 1;
    quietUntil = millis() + 400;
  }
}

