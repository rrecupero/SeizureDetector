#ifndef SAMPLING_H
#define SAMPLING_H

#include "motion.h"

constexpr uint16_t SAMPLE_RATE = 50;
constexpr uint16_t BUFFER_SIZE = 128;
constexpr uint16_t WINDOW_STEP = 64;

bool startSampling();
bool getMotionWindow(IMUSample *output);

#endif
