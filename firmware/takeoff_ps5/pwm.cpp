#include "pwm.h"
#include <ESP32Servo.h>
#include "config.h"

static ESP32PWM motors[2]; // one PWM per motor

bool motorPwmAttach(int index, int pin) {
    motors[index].attachPin(pin, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    motors[index].write(0); // s & st
    return motors[index].attached();
}

void motorPwmWrite(int index, uint32_t duty) {
    motors[index].write(duty);
}