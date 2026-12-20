#pragma once

#include <Arduino.h>

struct PadState {
  float fwd = 0;        // left stick up/down: + forward
  float steer = 0;      // left stick left/right: + right
  float rx = 0;         // right stick left/right 
  float ry = 0;         // right stick up/down 
  bool r1 = false;      // claw close 
  bool l1 = false;      // claw open 
  bool triangle = false;
  bool circle = false;
  bool modifier = false;   // Options or Create held 
  uint8_t dpad = 0;        // D-pad buttons, one bit each

  // true when every stick is centred and nothing is pressed (needed to arm)
  bool neutral() const {
    return fwd == 0 && steer == 0 && rx == 0 && ry == 0 && !r1 && !l1 && !circle && dpad == 0;
  }
};