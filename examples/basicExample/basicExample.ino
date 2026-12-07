// basicExample.ino - read the controls: buttons, sticks, triggers.
//
// First time: hold PS + Create on the controller until the lightbar flashes.

#include <ps5Controller.h>

static const struct { const char* name; ps5Controller::Button& button; } kButtons[] = {
  {"cross", ps5.cross}, {"circle", ps5.circle}, {"square", ps5.square}, {"triangle", ps5.triangle},
  {"up", ps5.up}, {"down", ps5.down}, {"left", ps5.left}, {"right", ps5.right},
  {"L1", ps5.l1}, {"R1", ps5.r1}, {"L3", ps5.l3}, {"R3", ps5.r3},
  {"create", ps5.share}, {"options", ps5.options}, {"PS", ps5.ps_btn}, {"touchpad", ps5.touchpad}, {"mute", ps5.mute},
};

void setup() {
  Serial.begin(115200);
  ps5.begin();   // returns at once; connects in the background
}

void loop() {
  if (!ps5.isConnected()) return;
  for (auto& k : kButtons) if (k.button.pressed) Serial.printf("%s pressed\n", k.name);

  static uint32_t tPrint = 0;
  if (millis() - tPrint >= 200) {
    tPrint = millis();
    Serial.printf("L(%4d,%4d) R(%4d,%4d) L2 %3u R2 %3u\n", ps5.lx, ps5.ly, ps5.rx, ps5.ry, ps5.l2, ps5.r2);
  }
}
