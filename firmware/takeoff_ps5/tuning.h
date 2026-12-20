#pragma once
// Live tuning link for ROS 2, chosen by TUNING_MODE in config.h.
// USB serial tuning always works on top of this (handled in takeoff_ps5.ino).

void startTuning(); // mode 1: start Wi-Fi + the web server task. Mode 0: does nothing
const char* tuningState(); // short text for status lines