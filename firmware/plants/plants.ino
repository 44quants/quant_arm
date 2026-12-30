// Copyright (C) 2026 Krzysztof Suchcicki
// SPDX-License-Identifier: AGPL-3.0-or-later
/* QuantArm plant helper: one peristaltic pump and up to four capacitive soil sensors.
 *
 * Board: Seeed XIAO ESP32-S3 (any ESP32 works, change the pins). Arduino IDE, "USB CDC On Boot: Enabled".
 *
 * Line protocol, 115200 baud:
 *   P <ml>        pump 1..200 ml, answers OK when finished
 *   M             moisture of every sensor in percent: "41 63 0 0"
 *   R             raw sensor readings in millivolts, for calibration
 *   C <ms_per_ml> store the pump calibration
 *   D <ch> <mv>   store "dry" (sensor in air);   W <ch> <mv>   store "wet" (sensor in water)
 *   X             stop the pump at once (also works while pumping)
 *
 * The pump can never run away: every dose has a time limit in the main loop, a separate
 * hardware timer cuts the output if the loop hangs, and there is a limit per hour.
 */
#include <Preferences.h>

const int PUMP = D10;                    // relay module or logic-level MOSFET
const int PUMP_ON = HIGH;                // LOW for relay modules that switch on a low input
const int SOIL[4] = {A0, A1, A2, A3};
const uint32_t MAX_MS = 180000;          // longest single dose
const float MAX_ML_PER_HOUR = 500;

Preferences store;
hw_timer_t *guard;
float msPerMl;
int dry[4], wet[4];
float hourMl = 0;
uint32_t hourStart = 0;

void ARDUINO_ISR_ATTR cut() { digitalWrite(PUMP, !PUMP_ON); }

int readMv(int ch) {
  long s = 0;
  for (int i = 0; i < 32; i++) s += analogReadMilliVolts(SOIL[ch]);
  return s / 32;
}

void pump(float ml) {
  if (!(ml >= 1 && ml <= 200)) { Serial.println("ERR amount must be 1 to 200 ml"); return; }
  if (millis() - hourStart > 3600000UL) { hourStart = millis(); hourMl = 0; }
  if (hourMl + ml > MAX_ML_PER_HOUR) { Serial.println("ERR hourly limit reached"); return; }
  uint32_t t = ml * msPerMl;
  if (t > MAX_MS) { Serial.println("ERR dose takes too long, check the calibration"); return; }
  timerRestart(guard);
  timerAlarm(guard, (uint64_t)(t + 1000) * 1000, false, 0);  // microseconds
  uint32_t t0 = millis();
  digitalWrite(PUMP, PUMP_ON);
  bool stopped = false;
  while (millis() - t0 < t) {
    if (Serial.available() && toupper(Serial.read()) == 'X') { stopped = true; break; }
    delay(2);
  }
  digitalWrite(PUMP, !PUMP_ON);
  hourMl += ml * float(millis() - t0) / t;
  Serial.println(stopped ? "ERR stopped" : "OK");
}

void setup() {
  digitalWrite(PUMP, !PUMP_ON);
  pinMode(PUMP, OUTPUT);
  digitalWrite(PUMP, !PUMP_ON);
  Serial.begin(115200);
  Serial.setTimeout(200);
  store.begin("plants");
  msPerMl = store.getFloat("ms", 600);   // about 100 ml/min; measure yours
  for (int i = 0; i < 4; i++) {
    dry[i] = store.getInt(("d" + String(i)).c_str(), 2300);
    wet[i] = store.getInt(("w" + String(i)).c_str(), 1000);
  }
  guard = timerBegin(1000000);
  timerAttachInterrupt(guard, &cut);
}

void loop() {
  if (!Serial.available()) { delay(2); return; }
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (!s.length()) return;
  char c = toupper(s[0]);
  float a = 0;
  int b = 0;
  int n = sscanf(s.c_str() + 1, "%f %d", &a, &b);
  int ch = int(a);
  if (c == 'P' && n >= 1) pump(a);
  else if (c == 'X') { digitalWrite(PUMP, !PUMP_ON); Serial.println("OK"); }
  else if (c == 'M' || c == 'R') {
    for (int i = 0; i < 4; i++) {
      int mv = readMv(i);
      int span = max(1, dry[i] - wet[i]);
      Serial.print(c == 'R' ? mv : constrain((dry[i] - mv) * 100 / span, 0, 100));
      Serial.print(i < 3 ? " " : "\n");
    }
  } else if (c == 'C' && n >= 1 && a >= 20 && a <= 5000) { msPerMl = a; store.putFloat("ms", a); Serial.println("OK"); }
  else if ((c == 'D' || c == 'W') && n == 2 && ch >= 0 && ch < 4) {
    (c == 'D' ? dry : wet)[ch] = b;
    store.putInt((String(c == 'D' ? "d" : "w") + ch).c_str(), b);
    Serial.println("OK");
  } else Serial.println("ERR unknown command");
}
