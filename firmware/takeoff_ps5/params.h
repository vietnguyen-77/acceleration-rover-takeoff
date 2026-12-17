#pragma once
// live tunable settings: one float per line of params_table.h
#include <Arduino.h>

struct Params {
    #define PARAM(name, def, lo, hi, help) float name;
    #include "params_table.h"
    #undef PARAM
};

extern Params tune; // one copy everything reads

