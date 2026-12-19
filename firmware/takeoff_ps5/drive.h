#pragma once
// skid steering
#include <Arduino.h>

class Drive {
    public:
    bool begin(); 

    // fwd and steer are -1..1 (+fwd = forward, +steer = right), call every control tick
    void update(float fwd, float steer, float dt);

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

    void applySide(bool leftSide, float value);
};