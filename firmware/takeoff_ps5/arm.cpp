#include "arm.h"
#include "config.h"
#include "params.h"
#include "pwm.h"

// right stick: how much further the other axis must be pushed to take over
static const float SWITCH_MARGIN = 0.25f;

// keep v inside lo..hi
static float clampf(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

// Joint
bool Joint::attach() {
  bool ok = servoAttach(index, pin, usMin, usMax);
  if (!ok) {
    return false;
  }
  write();
  return true;
}

// angle (0..180) to a pulse width between usMin and usMax
void Joint::write() {
  float us = usMin + clampf(angle, 0, 180) / 180.0f * (usMax - usMin);
  servoWriteUs(index, (int)lroundf(us));
}

// move toward target (kept inside lo..hi) by at most maxStep degrees
bool Joint::stepToward(float target, float maxStep, float lo, float hi) {
  target = clampf(target, lo, hi);
  float gap = target - angle;
  if (fabsf(gap) < 0.01f) {
    return false;   // already there
  }
  angle = angle + clampf(gap, -maxStep, maxStep);
  write();
  return true;
}

// move by delta degrees, staying inside lo..hi
bool Joint::nudge(float delta, float lo, float hi) {
  float next = clampf(angle + delta, lo, hi);
  if (fabsf(next - angle) < 0.0001f) {
    return false;   // at a limit, can't move
  }
  angle = next;
  write();
  return true;
}

// Arm
bool Arm::begin(uint32_t gapMs) {
  baseJ.index = 0;
  baseJ.pin = PIN_SERVO_BASE;
  baseJ.usMin = BASE_US_MIN;
  baseJ.usMax = BASE_US_MAX;
  baseJ.angle = tune.stow_base;

  elbowJ.index = 1;
  elbowJ.pin = PIN_SERVO_ELBOW;
  elbowJ.usMin = ELBOW_US_MIN;
  elbowJ.usMax = ELBOW_US_MAX;
  elbowJ.angle = tune.stow_elbow;

  clawJ.index = 2;
  clawJ.pin = PIN_SERVO_CLAW;
  clawJ.usMin = CLAW_US_MIN;
  clawJ.usMax = CLAW_US_MAX;
  clawJ.angle = tune.claw_open;

  // one at a time, so three servos don't jump at once and brown out the board
  Joint* order[3] = {&clawJ, &elbowJ, &baseJ};
  bool ok = true;
  for (int i = 0; i < 3; i++) {
    ok = order[i]->attach() && ok;
    delay(gapMs);   // let this servo finish its jump before the next one starts
  }
  return ok;
}

// preset as a word, for status messages
const char* Arm::presetName(Preset p) {
  switch (p) {
    case Preset::Stow:
      return "stow";
    case Preset::Grab:
      return "grab";
    case Preset::Lift:
      return "lift";
    default:
      return "none";
  }
}

bool Arm::update(const ArmInput& in, bool accuracy, float dt) {
  bool moved = move(in, accuracy, dt);
  bigMoved = moved && rampJoint != &clawJ;
  if (!moved) {
    rampAmount = 0;   // the next move starts gradually again
  }
  return moved;
}

// gradual start: a joint's speed builds from 0 to full, so a servo never starts
// with a jerk (and a current spike). Base and elbow take at least BIG_SERVO_RAMP_S.
float Arm::rampFor(const Joint* j, float dt) {
  if (j != rampJoint) {   // a different joint started moving: start from 0
    rampJoint = j;
    rampAmount = 0;
  }
  float rampS = tune.arm_ramp;
  if (j != &clawJ) {
    rampS = fmaxf(rampS, BIG_SERVO_RAMP_S);
  }
  if (rampS > 0) {
    rampAmount = fminf(rampAmount + dt / rampS, 1.0f);
  } else {
    rampAmount = 1.0f;
  }
  return rampAmount;
}

// base and elbow never go faster than BIG_SERVO_MAX_DPS, whatever the setting says
float Arm::speedFor(const Joint* j, float speed) const {
  if (j == &clawJ) {
    return speed;
  }
  return fminf(speed, BIG_SERVO_MAX_DPS);
}

bool Arm::move(const ArmInput& in, bool accuracy, float dt) {
  float k = 1.0f;   // speed factor
  if (accuracy) {
    k = tune.arm_acc;
  }

  // Claw: hold R1 to close, L1 to open. Stops by itself at claw_closed / claw_open.
  if (in.clawClose != in.clawOpen) {
    float lo = fminf(tune.claw_open, tune.claw_closed);
    float hi = fmaxf(tune.claw_open, tune.claw_closed);
    float target;
    if (in.clawClose) {
      target = tune.claw_closed;
    } else {
      target = tune.claw_open;
    }
    if (fabsf(clampf(target, lo, hi) - clawJ.angle) >= 0.01f) {   // not there yet
      float step = tune.claw_speed * k * rampFor(&clawJ, dt) * dt;
      if (clawJ.stepToward(target, step, lo, hi)) {
        return true;
      }
    }
  }

  // Right stick: whichever axis is pushed further drives its joint; the other waits
  float ax = fabsf(in.rx);
  float ay = fabsf(in.ry);
  if (ax > 0 || ay > 0) {
    if (axis == Axis::None) {
      if (ax >= ay) {
        axis = Axis::Base;
      } else {
        axis = Axis::Elbow;
      }
    } else if (axis == Axis::Base && ay > ax + SWITCH_MARGIN) {
      axis = Axis::Elbow;
    } else if (axis == Axis::Elbow && ax > ay + SWITCH_MARGIN) {
      axis = Axis::Base;
    }
    preset = Preset::None;   // manual control cancels a preset

    if (axis == Axis::Base) {
      float step = in.rx * speedFor(&baseJ, tune.base_speed) * k * rampFor(&baseJ, dt) * dt;
      return baseJ.nudge(step, tune.base_min, tune.base_max);
    }
    float step = in.ry * speedFor(&elbowJ, tune.elbow_speed) * k * rampFor(&elbowJ, dt) * dt;
    return elbowJ.nudge(step, tune.elbow_min, tune.elbow_max);
  }
  axis = Axis::None;   // stick let go

  // Preset, one joint after another
  return runPreset(k, dt);
}

bool Arm::runPreset(float k, float dt) {
  while (preset != Preset::None) {
    Joint* j = nullptr;
    float target = 0;

    // which joint this step moves, and where to
    if (preset == Preset::Stow && presetStep == 0) {   // stow: elbow up first...
      j = &elbowJ;
      target = tune.stow_elbow;
    } else if (preset == Preset::Stow && presetStep == 1) {   // ...then centre the base
      j = &baseJ;
      target = tune.stow_base;
    } else if (preset == Preset::Grab && presetStep == 0) {
      j = &elbowJ;
      target = tune.grab_elbow;
    } else if (preset == Preset::Lift && presetStep == 0) {
      j = &elbowJ;
      target = tune.lift_elbow;
    }

    if (j == nullptr) {   // no step left: preset finished
      preset = Preset::None;
      return false;
    }

    float lo;
    float hi;
    float speed;
    if (j == &baseJ) {
      lo = tune.base_min;
      hi = tune.base_max;
      speed = tune.base_speed;
    } else {
      lo = tune.elbow_min;
      hi = tune.elbow_max;
      speed = tune.elbow_speed;
    }

    if (fabsf(clampf(target, lo, hi) - j->angle) >= 0.01f) {   // not there yet
      float step = speedFor(j, speed) * k * rampFor(j, dt) * dt;
      if (j->stepToward(target, step, lo, hi)) {
        return true;
      }
    }
    presetStep++;   // this joint arrived; try the next step in this same tick
  }
  return false;
}