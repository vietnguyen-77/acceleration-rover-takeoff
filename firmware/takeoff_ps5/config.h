#pragma once

// compile settings for Takeoff Rover
#include <Arduino.h>

// Live tuning link
//  0 = USB serial only. Bluetooth only, no Wi-Fi: use this for competition runs.
//  1 = Wi-Fi: the rover makes its own network, and ROS 2 on the laptop tunes it
//      through http://192.168.4.1/status and /cmd. USB serial works in both modes.
#define TUNING_MODE 0
#if TUNING_MODE != 0 && TUNING_MODE != 1
#error "TUNING_MODE must be 0 (USB serial) or 1 (Wi-Fi)"
#endif

// Wi-Fi network the rover creates in mode 1
#define WEB_AP_SSID "TakeoffTune"
#define WEB_AP_PASS "12345678"   // 8+ characters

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

// ESP32 Servo library picks real LEDC timers and channels
constexpr int CH_MOTOR_A = 0;
constexpr int CH_MOTOR_B = 1;
constexpr int CH_BASE    = 2;
constexpr int CH_ELBOW   = 3;
constexpr int CH_CLAW    = 4;

constexpr int MOTOR_PWM_FREQ = 1000;   // Hz; the L298N switches slowly
constexpr int MOTOR_PWM_BITS = 8;      // duty 0..255 (min_duty/max_duty use this scale)
constexpr int SERVO_PWM_FREQ = 50;     // 20 ms frame
constexpr int SERVO_PWM_BITS = 14;     // about 1.2 us per step

// Arm power protection
constexpr float BIG_SERVO_MAX_DPS = 45.0f; // base and elbow never faster than this (deg/s)
constexpr float BIG_SERVO_RAMP_S = 0.4f;  // base and elbow ease in over at least this long
constexpr bool BIG_SERVO_STOPS_WHEELS = true; // wheels pause while the base or elbow moves
constexpr uint32_t BOOT_SERVO_GAP_MS = 600; // startup: time between servos
constexpr uint32_t BOOT_SERVO_GAP_AFTER_BROWNOUT_MS = 1500; // ...slower after a power-dip reset
// Timing
constexpr uint32_t CONTROL_PERIOD_MS = 10;   // drive + arm update: 100 Hz