#pragma once
// motorPWM through ESP32 library 
// library picks LEDC timer itself, making sure motor & servos stay separate timers

#include <Arduino.h>

// motors: index 0 = channel A (ENA, left side), 
// 1 = channel B (ENB, right side)
bool motorPwmAttach(int index, int pin); // start pwm on that pin; duty 0
void motorPwmWrite(int index, uint32_t duty); // 0 = off, 255 = full power

// servos: index 0 = base, 1 = elbow, 2 = claw. Pulse width in microseconds
bool servoAttach(int index, int pin, int usMin, int usMax); // start the servo on that pin
void servoWriteUs(int index, int us); // send one pulse width