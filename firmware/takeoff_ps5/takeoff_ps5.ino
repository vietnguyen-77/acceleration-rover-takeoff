#include "config.h"
#include "params.h"


// print reply line to Serial monitor
void serialReply(const char* line, void* ctx) {
  Serial.println(line);
}

// collect typed characters until enter then run line as command
void serialTuning() {
  static char buf[128];
  static size_t len = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        buf[len] = '\0';
        handleCommand(buf, serialReply, nullptr);
        len = 0;
      }
    } else if (len < sizeof buf - 1) {
      buf[len++] = c;
    }
  }
}


void setup() {   
  const int motorPins[] = {PIN_ENA, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, PIN_ENB};
  for (int p : motorPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  Serial.begin(115200);
  delay(200);
  loadParams();
  Serial.println("Type 'help' here for tuning commands");
  Serial.println("\nTakeoff rover: skeleton build");
  Serial.printf("Motors: ENA=%d IN1=%d IN2=%d IN3=%d IN4=%d ENB=%d\n",
                PIN_ENA, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, PIN_ENB);
  Serial.printf("Servos: base=%d elbow=%d claw=%d\n",
                PIN_SERVO_BASE, PIN_SERVO_ELBOW, PIN_SERVO_CLAW);
}

void loop() {
  serialTuning();
}