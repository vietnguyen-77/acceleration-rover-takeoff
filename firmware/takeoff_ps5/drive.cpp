#include "drive.h"
#include "config.h"
#include "params.h"
#include "pwm.h"

static const uint32_t MAX_DUTY = (1u << MOTOR_PWM_BITS) - 1;   // 255 with 8 bits

static float expo (float x, float e) {
    return (1.0f - e) * x + e * x * x * x;
}

static float ramp (float cur, float target, float up, float down, float dt) {
    bool growing = fabsf(target) > fabsf(cur) && target * cur >=0;
    float rate; 
    if (growing) {
        rate = up;
    } else {
        rate = down;
    }
    float step = rate * dt;
    if (target > cur) {
        return fminf(cur + step, target);
    }
    return fmaxf(cur - step, target);
}


bool Drive::begin() {
    const int dirPins[] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
    for (int p : dirPins) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    bool ok = motorPwmAttach(0, PIN_ENA);
    ok = motorPwmAttach(1, PIN_ENB) && ok; // true only if ENB & ENA 
    return ok;
}

void Drive::update(float fwd, float steer, bool accuracy, float cap, float dt, uint32_t now) {
   
   nowMs = now;
   slow = accuracy;
   
    float topSpeed;
    float turnStrength;

    if (accuracy) {
        topSpeed = tune.acc_drive;
        turnStrength = tune.acc_steer;
    } else {
        topSpeed = tune.max_speed;
        turnStrength = tune.turn_rate;
    }

    // stick feel, expo curve, scale to top speed and turn strength
   float fwdTarget = expo(fwd, tune.throttle_expo) * topSpeed; // speed we want

   // less steering the faster you go, hs_turn at full speed
   float speedFactor = 1.0f - (1.0f - tune.hs_turn) * fminf(fabsf(fwdOut), 1.0f); // turning amount scaled with speed
   float turnTarget = expo(steer, tune.steer_expo) * turnStrength * speedFactor;  // how hard to turn right now

   // ramps, move gradually towards target
   fwdOut = ramp(fwdOut, fwdTarget, tune.accel, tune.decel, dt); // speed now
   turnOut = ramp(turnOut, turnTarget, tune.turn_accel, tune.turn_decel, dt); 

   // mix: steering right speeds up the left side and slows the right side
   float l = fwdOut + turnOut;
   float r = fwdOut - turnOut;

   // keep both inside -1..1 without changing their ratio
   float biggest = fmaxf(1.0f, fmaxf(fabsf(l), fabsf(r)));
   l = l / biggest;
   r = r / biggest;

   // slow one side a little so rover drives straight
   if (tune.trim > 0) {
    l = l * (1.0f - tune.trim);
   } else {
    r = r * (1.0f + tune.trim);
   }

   // never more than cap (0 while the base or elbow moves)
   outL = fmaxf(-cap, fminf(cap, l));
   outR = fmaxf(-cap, fminf(cap, r));
   applySide(true, outL);
   applySide(false, outR);
}

void Drive::applySide(bool leftSide, float value) {
    // L298N, per channel: 
    // EN = power (PWM). IN1 high + IN2 low = forward, the opposite = backward, 
    // both low = coast
    bool invert;
    if (leftSide) {
        invert = paramFlag(tune.invert_left);
    } else {
        invert = paramFlag(tune.invert_right);
    }
    if (invert) {
        value = -value;
    }
    // which L298N channel drives this side: left = A, right = B
    int m;
    int in1;
    int in2;
    if (leftSide) {
        m = 0;
        in1 = PIN_IN1;
        in2 = PIN_IN2;
    } else {
        m = 1;
        in1 = PIN_IN3;
        in2 = PIN_IN4;
    }
    // stopped = coast
    if (fabsf(value) < 0.01f) {
        motorPwmWrite(m, 0);
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
        lastDir[m] = 0;
        return;
    }
    // direction
    int8_t dir;
    if (value > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        dir = 1;
    } else {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        dir = -1;
    }
    // just started or reversed: start a kick
    if (dir != lastDir[m]) {
        lastDir[m] = dir;
        kickUntil[m] = nowMs + (uint32_t)tune.acc_kick_ms;
    }

    // power with deadband
    float lo;
    if (slow) {
        lo = fminf(tune.acc_min_duty, tune.min_duty);
    } else {
        lo = tune.min_duty;
    }
    float hi = fmaxf(tune.max_duty, lo);
    float amount = fminf(fabsf(value), 1.0f);
    long duty = lroundf(lo + amount * (hi - lo));
    // during the kick, push at least min_duty
    bool kicking = (int32_t)(nowMs - kickUntil[m]) < 0;
    if (slow && kicking && duty < (long)tune.min_duty) {
        duty = (long)tune.min_duty;
    }
    motorPwmWrite(m, (uint32_t)constrain(duty, 0L, (long)MAX_DUTY)); // clamp & send
}

    