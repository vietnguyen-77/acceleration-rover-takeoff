#pragma once
// snapshot of what the rover is doing
// status command reads it
#include <Arduino.h>

struct Telemetry {
  bool connected = false; // controller paired
  bool armed = false;
  bool accuracy = false;
  float left = 0; // wheel commands, -1..1
  float right = 0;
  float base = 0;// joint angles, degrees
  float elbow = 0;
  float claw = 0;
  const char* preset = "none"; // preset running right now
  const char* resetReason = "unknown";  // why the ESP32 last restarted
};

extern Telemetry telem;   // the one snapshot, defined in telemetry.cpp

void formatStatus(char* buf, size_t size); // writes one line of "key=value ..." into buf
const char* describeResetReason(); // why the ESP32 last restarted, as a word