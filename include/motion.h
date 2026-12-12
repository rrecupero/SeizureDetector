#ifndef MOTION_H
#define MOTION_H

#include <Arduino.h>

struct IMUSample {
    uint32_t timestamp;
    float ax, ay, az;
    float gx, gy, gz;
};

bool initIMU();
bool readIMU(IMUSample &sample);

#endif
