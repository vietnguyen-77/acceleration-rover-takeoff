#pragma once
// live tunable settings: one float per line of params_table.h
#include <Arduino.h>

struct Params {
    #define PARAM(name, def, lo, hi, help) float name; // find n replace
    #include "params_table.h"
    #undef PARAM
};

extern Params tune; // one copy everything reads

void defaultParams(); // default
void loadParams(); // default then whatever was saved
bool saveParams(); // write the settings to flash
bool paramFlag(float v); // 0/1 settings: true when >=0.5

// function that receives one line of reply text
typedef void (*Reply)(const char* line, void* ctx);

// run one typed cmd: name = value | name | dump | save | load | defaults | help
void handleCommand(const char* line, Reply reply, void* ctx);

