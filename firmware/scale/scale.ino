// Copyright (C) 2026 Krzysztof Suchcicki
// SPDX-License-Identifier: AGPL-3.0-or-later
/* QuantArm kitchen scale: load cell and HX711 on any ESP32.
 *
 * Streams the weight in grams, one number per line, about ten times a second, 115200 baud.
 * Commands:  T          tare (only when the platform is still)
 *            K <grams>  calibrate: a known weight of 200 g or more is on the platform
 *            V          version
 *
 * The arm subtracts the reading before each pour, so a slow drift does not matter. If the load cell
 * stops answering nothing is sent, and the arm stops pouring after 0.6 seconds.
 */
#include <Preferences.h>

const int DT = D4, SCK_PIN = D5;
Preferences store;
long zero;
float perGram;
float win[3];  // median of three: a single disturbed reading never gets out
int n = 0;

bool readRaw(long &v) {
  uint32_t t0 = millis();
  while (digitalRead(DT)) {
    if (millis() - t0 > 250) return false;
    delay(1);
  }
  uint32_t x = 0;
  portDISABLE_INTERRUPTS();  // SCK high for more than 60 us would switch the chip off
  for (int i = 0; i < 25; i++) {  // 24 bits, the 25th pulse selects channel A, gain 128
    digitalWrite(SCK_PIN, HIGH);
    delayMicroseconds(1);
    if (i < 24) x = (x << 1) | digitalRead(DT);
    digitalWrite(SCK_PIN, LOW);
    delayMicroseconds(1);
  }
  portENABLE_INTERRUPTS();
  if (x == 0x7FFFFF || x == 0x800000) return false;  // overload or broken wire
  v = (x & 0x800000) ? long(x) - 0x1000000L : long(x);
  return true;
}

bool average(int count, long &mean) {
  long long s = 0;
  long lo = LONG_MAX, hi = LONG_MIN, v;
  for (int i = 0; i < count; i++) {
    if (!readRaw(v)) return false;
    s += v;
    lo = min(lo, v);
    hi = max(hi, v);
  }
  mean = s / count;
  return float(hi - lo) / fabs(perGram) < 8;  // more than 8 g of movement: not still
}

void setup() {
  pinMode(DT, INPUT_PULLUP);  // an unplugged sensor reads "not ready"
  pinMode(SCK_PIN, OUTPUT);
  digitalWrite(SCK_PIN, LOW);
  Serial.begin(115200);
  Serial.setTimeout(100);
  store.begin("scale");
  zero = store.getLong("zero", 0);
  perGram = store.getFloat("k", 100);
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    char c = toupper(s[0]);
    long m;
    if (c == 'T') {
      if (average(10, m)) { zero = m; store.putLong("zero", zero); Serial.println("OK tare"); }
      else Serial.println("ERR not still or no load cell");
    } else if (c == 'K') {
      float g = s.substring(1).toFloat();
      if (g >= 200 && average(10, m) && labs(m - zero) > 1000) {
        perGram = float(m - zero) / g;
        store.putFloat("k", perGram);
        Serial.println("OK calibrated");
      } else Serial.println("ERR use K <grams> with 200 g or more, standing still");
    } else if (c == 'V') Serial.println("OK quantarm-scale 1");
  }
  long v;
  if (!readRaw(v)) return;
  win[n % 3] = (v - zero) / perGram;
  if (++n < 3) return;
  float a = win[0], b = win[1], c = win[2];
  Serial.println(max(min(a, b), min(max(a, b), c)), 1);
}
