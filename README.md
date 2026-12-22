# Takeoff Rover

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-purple.svg?logo=ros)](https://docs.ros.org/en/jazzy/)
[![ESP32](https://img.shields.io/badge/ESP32-Arduino-blue.svg?logo=espressif)](https://github.com/ricardoquesada/bluepad32)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

An ESP32 skid-steer rover with a 3-servo arm, driven with a PS5 controller, plus a ROS 2 package that shows the rover live in RViz and lets you tune it from a laptop over Wi-Fi.

I built the original for the Acceleration Takeoff competition (an obstacle course and block pickup). This repo is a clean rebuild of that code, done one stage at a time.

<img src="docs/media/rover.jpg" alt="The rover on a workbench, side view with the arm reaching forward" width="70%"/>

<p>
  <img src="docs/media/ps5.gif" alt="Arm swinging while someone works the PS5 controller" width="23%"/>
  <img src="docs/media/arm.gif" alt="Arm moving and claw opening, seen from above" width="23%"/>
  <img src="docs/media/claw.gif" alt="The claw assembly on its own, held on the bench" width="23%"/>
</p>

*Left to right: the arm swinging on PS5 control, the arm and claw from above, the claw on its own during testing.*

<img src="docs/media/twin.gif" alt="The twin in RViz running the fake rover loop" width="70%"/>

*The twin in RViz with `fake:=true` (sped up 1.5×): it drives an arc, moves the arm and claw, spins in accuracy mode, then runs the lift preset.*

## Contents

- [Quick start (no rover needed)](#quick-start-no-rover-needed)
- [Installation](#installation)
- [Running it](#running-it)
- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Controls](#controls)
- [Tuning](#tuning)
- [Tests](#tests)
- [Repo layout](#repo-layout)
- [Acknowledgements](#acknowledgements)

## Quick start (no rover needed)

On Ubuntu 24.04 with ROS 2 Jazzy installed:

```bash
git clone https://github.com/vietnguyen-77/acceleration-rover-takeoff.git
cd acceleration-rover-takeoff/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch takeoff_twin twin.launch.py fake:=true
```

RViz opens with the rover model. A fake rover node plays a 24 second loop: it drives in an arc, swings the base, moves the elbow, opens and closes the claw, spins slowly in accuracy mode, then runs the lift preset. The label above the rover shows the state, and the green line is the path it has driven.

## Installation

### ROS 2 package

You need ROS 2 Jazzy (Ubuntu 24.04). If you haven't used rosdep before, run `sudo rosdep init && rosdep update` once. Then follow the first five lines of the quick start above. `rosdep` installs everything listed in `package.xml`: robot_state_publisher, joint_state_publisher_gui, xacro, rviz2 and python3-tk.

### Firmware

1. In the Arduino IDE, go to **Settings → Additional boards manager URLs** and add:
   ```
   https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
   ```
2. In **Boards Manager**, install `esp32_bluepad32`. In **Library Manager**, install `ESP32Servo`.
3. Open `firmware/takeoff_ps5/takeoff_ps5.ino`. Select **ESP32 Dev Module** from the esp32_bluepad32 boards, and set the partition scheme to **Huge APP**.
4. Set `TUNING_MODE` in `config.h`:
   - `0`: Bluetooth and USB serial only. This is what I used for competition runs.
   - `1`: the rover also starts its own Wi-Fi network, `TakeoffTune`, for the ROS 2 side.
5. Upload, open the Serial Monitor at 115200 baud, and type `help`.

To pair the controller, hold **Create + PS** until the light bar blinks.

## Running it

All commands are run from `ros2_ws` after `source install/setup.bash`.

| Command | What you get |
|---|---|
| `ros2 launch takeoff_twin twin.launch.py fake:=true` | twin driven by made-up data |
| `ros2 launch takeoff_twin twin.launch.py` | twin following the real rover |
| `ros2 launch takeoff_twin twin.launch.py tuner:=true` | the same, plus the tuning window |
| `ros2 launch takeoff_twin twin.launch.py sliders:=true` | move each joint by hand to check the model |
| `ros2 launch takeoff_twin view.launch.py` | only the model and joint sliders |

For the real rover, flash it with `TUNING_MODE 1` and join the `TakeoffTune` Wi-Fi from the laptop. The password is set in `config.h`. Everything else is in launch arguments (`rover_url:=...`) and `config/twin.yaml`.

**Testing the Wi-Fi side without a rover:** `fake_web_rover.py` is a small HTTP server that answers like the firmware does.

```bash
python3 src/takeoff_twin/takeoff_twin/fake_web_rover.py          # terminal 1
ros2 launch takeoff_twin twin.launch.py rover_url:=http://localhost:8080 tuner:=true   # terminal 2
```

Move the `max_speed` slider and the twin speeds up or slows down.

## How it works

```mermaid
flowchart LR
    PS5[PS5 controller] -->|Bluetooth| FW

    subgraph ESP32
        FW[Drive, arm and settings] <--> WEB[Wi-Fi web server]
    end

    subgraph Laptop [Laptop, ROS 2]
        BRIDGE[web_bridge] -->|rover/status| TWIN[twin_bridge]
        TWIN --> RVIZ[RViz]
        BRIDGE <-->|status, commands, replies| TUNER[tuner]
    end

    WEB <-->|HTTP| BRIDGE
```

- The rover never waits on the laptop. The web server runs on the other core, so driving feels the same with or without ROS.
- `web_bridge` polls `/status` 10 times a second and publishes each line on `rover/status`. Anything published on `rover/cmd` is sent to `/cmd`, and the reply lines come back on `rover/reply`.
- `twin_bridge` turns each status line into joint angles (the base and elbow have 2:1 gears, so the joint turns half the servo angle) and publishes `joint_states`. It also estimates where the rover is from the wheel commands, because there are no encoders. That gives the "ghost" pose, the trail and the `odom → base_link` transform.
- The model is a URDF made from the team's CAD. `tools/cad_to_twin.py` converts the STEP and STL files into meshes in each link's frame.

<img src="docs/media/cad.png" alt="Team CAD of the rover" width="45%"/>

| Topic | Type | Publisher → subscribers |
|---|---|---|
| `rover/status` | `std_msgs/String` | web_bridge or fake_rover → twin_bridge, tuner |
| `rover/cmd` | `std_msgs/String` | tuner → web_bridge |
| `rover/reply` | `std_msgs/String` | web_bridge → tuner |
| `joint_states` | `sensor_msgs/JointState` | twin_bridge → robot_state_publisher |
| `twin/path` | `nav_msgs/Path` | twin_bridge → RViz |
| `twin/label` | `visualization_msgs/Marker` | twin_bridge → RViz |

## Hardware

<p>
  <img src="docs/media/bench.jpg" alt="The rover on a workbench from above at an angle" width="48%"/>
  <img src="docs/media/top.jpg" alt="Rover from above with the LiPo battery next to it" width="27%"/>
</p>

| Part | Used for |
|---|---|
| ESP32 dev board | everything |
| L298N motor driver | channel A drives the left motors, channel B the right |
| 4 yellow DC gear motors | skid steer drive |
| 2 × MG996R | arm base and elbow, each through a 2:1 printed gear pair |
| SG90 | claw |
| 2S (7.4 V) LiPo, 5200 mAh | power; the servos and the ESP32 share one 5 V supply |

| Signal | ESP32 pin |
|---|---|
| ENA (left PWM) | 33 |
| IN1 / IN2 (left direction) | 25 / 26 |
| IN3 / IN4 (right direction) | 27 / 14 |
| ENB (right PWM) | 12 |
| Base / elbow / claw servo | 19 / 18 / 21 |

Because the servos and the ESP32 share one supply, the firmware is careful about current:
- The wheels stop while the base or elbow is moving.
- The big servos have a speed limit and ease in.
- At boot the servos start one at a time, more slowly if the last reset was a brownout.

## Controls

| Input | Action |
|---|---|
| Let go of everything | arms the rover (it won't drive until you do) |
| Left stick | drive and steer |
| Right stick | base (left/right), elbow (up/down) |
| R1 / L1 (hold) | close / open the claw |
| Triangle | accuracy mode: slow crawl and slow arm |
| Circle (hold) | stop and disarm |
| D-pad up / down / left | lift / grab / stow preset |
| Options or Create + D-pad | save the arm's current pose as that preset |

Light bar: red = not armed, blue = armed, green = accuracy mode. The rover also disarms if the controller disconnects or goes quiet for `timeout_ms`.

## Tuning

Every setting is listed in `firmware/takeoff_ps5/params_table.h`, with its default, its range and a short description. You can change them live from the Serial Monitor, or from the tuner window over Wi-Fi.

```
max_speed=0.8     set a value (live, not saved yet)
max_speed         show one setting
dump              show all of them
save              write everything to flash
load              go back to what's saved
status            one status line
```

## Tests

```bash
cd ros2_ws/src/takeoff_twin
python3 -m pytest test/test_twin_core.py test/test_web_link.py
```

The tests cover the status parser, the joint and odometry maths, the smoothing, the settings parser, and the HTTP link against `fake_web_rover.py`. They don't need ROS running.

## Repo layout

```
firmware/takeoff_ps5/        ESP32 sketch
  takeoff_ps5.ino            controller, buttons, safety, main loop
  config.h                   pins, TUNING_MODE, power limits
  params_table.h             the 41 settings
  params.*                   settings in flash + command parser
  drive.*  arm.*  pwm.*      motors, arm, PWM output
  telemetry.*  tuning.*      status line, Wi-Fi link
ros2_ws/src/takeoff_twin/    ROS 2 package (ament_python)
  takeoff_twin/              web_bridge, twin_bridge, tuner, fake_rover, helpers
  launch/  config/  rviz/    launch files, twin settings, RViz layouts
  urdf/  meshes/             rover model
  tools/cad_to_twin.py       CAD → meshes
  test/                      pytest tests
```

## Acknowledgements

- [Bluepad32](https://github.com/ricardoquesada/bluepad32) for the PS5 controller support
- [ESP32Servo](https://github.com/madhephaestus/ESP32Servo) for the servo and motor PWM
- My Takeoff team for the chassis and arm CAD

## License

MIT. See [LICENSE](LICENSE).
