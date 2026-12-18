#pragma once

// compile settings for Takeoff Rover
#include "params.h"
#include <Arduino.h>

// motor driver
// channel A = OUT1/OUT2, channel B = OUT3, OUT4
constexpr int PIN_ENA = 33;   // channel A speed (PWM)
constexpr int PIN_IN1 = 25;   // channel A direction
constexpr int PIN_IN2 = 26;
constexpr int PIN_IN3 = 27;   // channel B direction
constexpr int PIN_IN4 = 14;
constexpr int PIN_ENB = 12;   // channel B speed (PWM)

// Servos
constexpr int PIN_SERVO_BASE  = 19;   // MG996R, base rotation
constexpr int PIN_SERVO_ELBOW = 18;   // MG996R, elbow
constexpr int PIN_SERVO_CLAW  = 21;   // SG90, claw

// Pulse width (microseconds) at 0 and 180 degrees
constexpr int BASE_US_MIN  = 500;
constexpr int BASE_US_MAX  = 2500;
constexpr int ELBOW_US_MIN = 500;
constexpr int ELBOW_US_MAX = 2500;
constexpr int CLAW_US_MIN  = 500;
constexpr int CLAW_US_MAX  = 2400;

// PWM (LEDC)
// Channels 0/1 share the motor timer; 2/3 and 4 use servo timers.
constexpr int CH_MOTOR_A = 0;
constexpr int CH_MOTOR_B = 1;
constexpr int CH_BASE    = 2;
constexpr int CH_ELBOW   = 3;
constexpr int CH_CLAW    = 4;

constexpr int MOTOR_PWM_FREQ = 1000;   // Hz; the L298N switches slowly
constexpr int MOTOR_PWM_BITS = 8;      // duty 0..255 (min_duty/max_duty use this scale)
constexpr int SERVO_PWM_FREQ = 50;     // 20 ms frame
constexpr int SERVO_PWM_BITS = 14;     // about 1.2 us per step

// Timing
constexpr uint32_t CONTROL_PERIOD_MS = 10;   // drive + arm update: 100 Hz