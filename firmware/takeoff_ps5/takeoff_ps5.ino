#include "config.h"
#include "params.h"
void setup() {

  // testing    
  const int motorPins[] = {PIN_ENA, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, PIN_ENB};
  for (int p : motorPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  Serial.begin(115200);
  delay(200);
  loadParams();
  Serial.printf("Param has %u settings\n", (unsigned)(sizeof(Params) / sizeof(float)));
  Serial.println("\nTakeoff rover: skeleton build");
  Serial.printf("Motors: ENA=%d IN1=%d IN2=%d IN3=%d IN4=%d ENB=%d\n",
                PIN_ENA, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, PIN_ENB);
  Serial.printf("Servos: base=%d elbow=%d claw=%d\n",
                PIN_SERVO_BASE, PIN_SERVO_ELBOW, PIN_SERVO_CLAW);
}

void loop() {
  delay(1000);
}