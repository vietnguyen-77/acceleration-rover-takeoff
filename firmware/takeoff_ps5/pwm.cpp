#include "pwm.h"
#include <ESP32Servo.h>
#include "config.h"

static ESP32PWM motors[2]; // one PWM per motor
static Servo servos[3];     // base, elbow, claw

bool motorPwmAttach(int index, int pin) {
    motors[index].attachPin(pin, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    motors[index].write(0); // s & st
    return motors[index].attached();
}

void motorPwmWrite(int index, uint32_t duty) {
    motors[index].write(duty);
}
bool servoAttach(int index, int pin, int usMin, int usMax) {
    servos[index].setPeriodHertz(SERVO_PWM_FREQ);
    servos[index].attach(pin, usMin, usMax);
    return servos[index].attached();
}

void servoWriteUs(int index, int us) {
    servos[index].writeMicroseconds(us);
}