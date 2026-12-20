#pragma once
// skid steering
#include <Arduino.h>

class Drive {
    public:
    bool begin(); 

    // fwd and steer are -1..1 (+fwd = forward, +steer = right), call every control tick
    // cap limits each side's power (used while an arm servo moves)
    void update(float fwd, float steer, bool accuracy, float cap, float dt, uint32_t now);

    float left () const { // last left
        return outL;
    }
    float right() const { // last right 
        return outR;
    }

private:
    float outL = 0;
    float outR = 0;
    float fwdOut = 0;
    float turnOut = 0;
    bool slow = false;
    uint32_t nowMs = 0;
    int8_t lastDir[2] = {0,0}; // small signed integer
    uint32_t kickUntil[2] = {0,0}; // unsigned integer

    void applySide(bool leftSide, float value);
};