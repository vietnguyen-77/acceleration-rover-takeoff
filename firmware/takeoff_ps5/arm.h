#pragma once
// Three-servo arm: base rotation, elbow, claw.
// Only one joint moves at a time (the servos share the 5 V supply with the ESP32),
// in this order: 1. claw (R1/L1 held)  2. right stick (axis pushed further wins)  3. preset
#include <Arduino.h>

// The D-pad poses
enum class Preset : uint8_t { None, Stow, Grab, Lift };

// What the controller asks the arm to do this tick
struct ArmInput {
  float rx = 0;             // right stick left/right, -1..1 (+ = right): base
  float ry = 0;             // right stick up/down, -1..1 (+ = up): elbow
  bool clawClose = false;   // R1 held
  bool clawOpen = false;    // L1 held
};

// One servo
struct Joint {
  int index = 0; // servo number in pwm.cpp: 0 = base, 1 = elbow, 2 = claw
  int pin = 0;
  int usMin = 500; // pulse width at 0 degrees
  int usMax = 2500; // pulse width at 180 degrees
  float angle = 90; // where we last sent it, in degrees

  bool attach();  // start the servo at angle
  void write();   // send angle to the servo
  bool stepToward(float target, float maxStep, float lo, float hi);  // false once it is there
  bool nudge(float delta, float lo, float hi); // false if it could not move
};

class Arm {
public:
  bool begin(uint32_t gapMs);   // attach the servos one at a time: stow pose, claw open

  // call every control tick; returns true if a joint moved
  bool update(const ArmInput& in, bool accuracy, float dt);

  bool bigServoMoving() const {   // base or elbow moved on the last update
    return bigMoved;
  }
  void startPreset(Preset p) {
    preset = p;
    presetStep = 0;
  }
  void cancelPreset() {
    preset = Preset::None;
  }
  Preset activePreset() const {   // the preset running now (None if none)
    return preset;
  }
  static const char* presetName(Preset p);   // "stow", "grab", "lift" or "none"
  float base() const {
    return baseJ.angle;
  }
  float elbow() const {
    return elbowJ.angle;
  }
  float claw() const {
    return clawJ.angle;
  }

private:
  enum class Axis : uint8_t { None, Base, Elbow };   // which joint the right stick drives

  Joint baseJ;
  Joint elbowJ;
  Joint clawJ;
  Axis axis = Axis::None;
  Preset preset = Preset::None;
  uint8_t presetStep = 0; // which step of the preset we are on

  const Joint* rampJoint = nullptr; // joint the gradual start is tracking
  float rampAmount = 0;   // 0..1 speed factor, builds up over arm_ramp seconds
  bool bigMoved = false; // base or elbow moved on the last update

  bool move(const ArmInput& in, bool accuracy, float dt);
  float rampFor(const Joint* j, float dt);
  float speedFor(const Joint* j, float speed) const;
  bool runPreset(float k, float dt);
};