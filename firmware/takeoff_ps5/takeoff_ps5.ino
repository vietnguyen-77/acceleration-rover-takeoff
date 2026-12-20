#include <Bluepad32.h>
#include "config.h"
#include "params.h"
#include "controls.h"
#include "drive.h"
#include "arm.h"
#include "telemetry.h"
#include "tuning.h"
Drive drive;
Arm arm;
ControllerPtr pad = nullptr;   // the paired controller, or nullptr if none
PadState ps; // latest controller report
PadState prev;   // the report before it (to spot button presses)
bool armed = false; // wheels only move when armed
bool accuracy = false;  // slow crawl mode (Triangle)
uint32_t lastReport = 0;  // millis() of the last controller report
uint32_t lastTick = 0;  // millis() at the last control update
uint32_t lastColor = 0xFFFFFFFF;  // last light bar colour sent (none yet)
bool wasArmMoving = false;  // arm moved on the last tick

// print reply line to Serial monitor
void serialReply(const char* line, void* ctx) {
  Serial.println(line);
}


// controller feedback
void buzz(uint16_t ms, uint8_t weak, uint8_t strong) {
  if (pad) {
    pad->playDualRumble(0, ms, weak, strong);
  }
}

// Light bar: red = not armed, blue = driving, green = accuracy mode
void showState() {
  if (!pad) {
    return;
  }
  uint32_t color;
  if (!armed) {
    color = 0xFF0000;
  } else if (accuracy) {
    color = 0x00FF28;
  } else {
    color = 0x003CFF;
  }
  if (color == lastColor) {   // only send when it changes
    return;
  }
  lastColor = color;
  pad->setColorLED((color >> 16) & 0xFF, (color >> 8) & 0xFF, color & 0xFF);
}

// Connection
void onConnect(ControllerPtr ctl) {
  // Don't check isGamepad() here: the type only arrives with the first data report
  if (pad) {
    Serial.println("Ignoring an extra controller.");
    return;
  }
  pad = ctl;
  armed = false;
  ps = PadState();
  prev = PadState();
  lastColor = 0xFFFFFFFF;
  BP32.enableNewBluetoothConnections(false);   // no other controller can join; ours can still reconnect
  Serial.printf("Connected: %s. Centre the sticks and let go of everything to arm.\n",
                ctl->getModelName().c_str());
}

void onDisconnect(ControllerPtr ctl) {
  if (ctl != pad) {
    return;
  }
  pad = nullptr;
  armed = false;
  arm.cancelPreset();
  BP32.enableNewBluetoothConnections(true);    // let it pair again without resetting the ESP32
  Serial.println("Controller disconnected. Wheels stopped. Press PS to reconnect.");
}

void disarm(const char* reason) {
  armed = false;
  arm.cancelPreset();
  buzz(300, 255, 255);
  Serial.printf("%s: stopped. Let go of everything to re-arm.\n", reason);
}

// Input
// Raw stick (-512..511) to -1..1, with the deadzone removed
float stick(int32_t raw) {
  float dz = tune.deadzone;
  float mag = fabsf((float)raw);
  if (mag <= dz) {
    return 0;
  }
  float amount = fminf((mag - dz) / (511.0f - dz), 1.0f);
  return copysignf(amount, (float)raw);   // put the sign back
}

void readPad() {
  prev = ps;
  ps.steer = stick(pad->axisX());
  ps.fwd = -stick(pad->axisY());   // stick up is negative, so flip it
    ps.rx = stick(pad->axisRX());
  if (paramFlag(tune.invert_base)) {
    ps.rx = -ps.rx;
  }
  ps.ry = -stick(pad->axisRY());
  if (paramFlag(tune.invert_elbow)) {
    ps.ry = -ps.ry;
  }
  ps.r1 = pad->r1();
  ps.l1 = pad->l1();
  ps.triangle = pad->y();  // Bluepad32 uses Xbox names: y = Triangle
  ps.circle = pad->b();  // b = Circle
  ps.dpad = pad->dpad();
  ps.modifier = (pad->miscButtons() & (MISC_BUTTON_SELECT | MISC_BUTTON_START)) != 0;
}

// Options/Create + D-pad: store the arm's current pose as that preset, and save it
void teachPreset(uint8_t pressed) {
  const char* name = nullptr;
  if (pressed & DPAD_UP) {
    tune.lift_elbow = arm.elbow();
    name = "lift_elbow";
  } else if (pressed & DPAD_DOWN) {
    tune.grab_elbow = arm.elbow();
    name = "grab_elbow";
  } else if (pressed & DPAD_LEFT) {
    tune.stow_elbow = arm.elbow();
    tune.stow_base = arm.base();
    name = "stow_elbow";
  }
  if (name == nullptr) {
    return;   // some other D-pad button
  }
  bool ok = saveParams();
  buzz(250, 200, 0);
  Serial.printf("Preset taught: base %.1f, elbow %.1f (%s)\n", arm.base(), arm.elbow(), name);
  if (!ok) {
    Serial.println("SAVE FAILED");
  }
}

void handleButtons() {
  if (ps.circle) {  // e-stop while held
    if (armed) {
      disarm("E-stop");
    }
    return;
  }
  if (ps.triangle && !prev.triangle) {   // just pressed: toggle accuracy mode
    accuracy = !accuracy;
    if (accuracy) {
      buzz(150, 0, 200);
      Serial.println("Accuracy mode ON");
    } else {
      buzz(60, 120, 0);
      Serial.println("Accuracy mode off");
    }
  }
    uint8_t pressed = ps.dpad & ~prev.dpad;   // D-pad buttons that just went down
  if (pressed) {
    if (ps.modifier) {
      teachPreset(pressed);
    } else if (armed) {
      if (pressed & DPAD_UP) {
        arm.startPreset(Preset::Lift);
      } else if (pressed & DPAD_DOWN) {
        arm.startPreset(Preset::Grab);
      } else if (pressed & DPAD_LEFT) {
        arm.startPreset(Preset::Stow);
      }
    }
  }
  if (!armed && ps.neutral()) {  // everything let go: safe to arm
    armed = true;
    buzz(80, 0, 160);
    Serial.println("Armed.");
  }
}

// Control (100hz) 
void control(float dt, uint32_t now) {
  ArmInput ai;
  float fwd = 0;
  float steer = 0;
  if (armed) {
    fwd = ps.fwd;
    steer = ps.steer;
    ai.rx = ps.rx;
    ai.ry = ps.ry;
    ai.clawClose = ps.r1;
    ai.clawOpen = ps.l1;
  }
  bool armMoving = armed && arm.update(ai, accuracy, dt);

  // wheels and big servos never pull current at the same moment (see config.h)
  float cap = 1.0f;
  if (armMoving) {
    if (BIG_SERVO_STOPS_WHEELS && arm.bigServoMoving()) {
      cap = 0.0f;
    } else {
      cap = tune.servo_cap;
    }
  }
  drive.update(fwd, steer, accuracy, cap, dt, now);

  if (wasArmMoving && !armMoving) {   // handy while setting limits and presets
    Serial.printf("Arm at base %.1f, elbow %.1f, claw %.1f\n", arm.base(), arm.elbow(), arm.claw());
  }
  wasArmMoving = armMoving;

  // snapshot for the status command 
  telem.connected = pad != nullptr;
  telem.armed = armed;
  telem.accuracy = accuracy;
  telem.left = drive.left();
  telem.right = drive.right();
  telem.base = arm.base();
  telem.elbow = arm.elbow();
  telem.claw = arm.claw();
  telem.preset = Arm::presetName(arm.activePreset());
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
  bool ok = drive.begin();

  Serial.begin(115200);
  delay(200);
  telem.resetReason = describeResetReason();
  loadParams();

  // servos to the stow pose, one at a time. After a power-dip reset, slower still,
  // so the startup jumps don't dip the supply again and reset it in a loop
  uint32_t servoGap = BOOT_SERVO_GAP_MS;
  if (strcmp(telem.resetReason, "BROWNOUT") == 0) {
    servoGap = BOOT_SERVO_GAP_AFTER_BROWNOUT_MS;
  }
  ok = arm.begin(servoGap) && ok;

  if (!ok) {
    Serial.println("WARNING, Motor or servo setup failed");
  }

  BP32.setup(&onConnect, &onDisconnect);
  BP32.enableVirtualDevice(false);              // ignore the touchpad-as-mouse device
  BP32.enableNewBluetoothConnections(true);
  startTuning();   // Wi-Fi link for ROS 2 (only when TUNING_MODE is 1)

  Serial.printf("\nTakeoff rover ready. Last reset: %s. Tuning link: %s\n", telem.resetReason, tuningState());
  if (strcmp(telem.resetReason, "BROWNOUT") == 0) {
    Serial.println("Last restart was a BROWNOUT: the 5 V supply dipped (servos + motors). Started the servos slowly.");
  }
  Serial.printf("Drive directions: invert_left=%d invert_right=%d\n",
                paramFlag(tune.invert_left), paramFlag(tune.invert_right));
  Serial.println("Pair the PS5 controller: hold Create + PS until the light bar blinks.");
  Serial.println("Type 'help' here for tuning commands.");

  lastTick = millis();
}

void loop() {
  bool updated = BP32.update();   // fetch new controller data, if any
  uint32_t now = millis();
  bool connected = pad && pad->isConnected();

  if (updated && connected && pad->hasData() && pad->isGamepad()) {
    lastReport = now;
    readPad();
    handleButtons();
  }

  // safety: stop if the controller disappears or goes quiet
  if (armed && !connected) {
    disarm("Controller lost");
  } else if (armed && now - lastReport >= (uint32_t)tune.timeout_ms) {
    disarm("Controller went quiet");
  }

  showState();
  serialTuning();

  // every CONTROL_PERIOD_MS (10 ms = 100 times a second)
  if (now - lastTick >= CONTROL_PERIOD_MS) {
    float dt = fminf((now - lastTick) / 1000.0f, 0.05f);   // seconds, capped after a long pause
    lastTick = now;
    control(dt, now);
  }
  delay(1);   // give the Bluetooth task time to run
}