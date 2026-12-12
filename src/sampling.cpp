#include "sampling.h"
#include <mbed.h>

using namespace rtos;

static mbed::Ticker sampleTicker;
static Thread sampler(osPriorityAboveNormal);
static EventFlags sampleFlags;
static Mutex bufferMutex;

static IMUSample motionBuffer[BUFFER_SIZE];

static uint16_t writeIndex = 0;
static uint16_t sampleCount = 0;
static uint16_t newSamples = 0;

//ticker interrupt
static void onSampleTick() {
    sampleFlags.set(0x01);
}

//background sampling thread
static void samplingThread() {
    while (true) {
        sampleFlags.wait_any(0x01);

        IMUSample sample;

        //discard incomplete windows after read failures
        if (!readIMU(sample)) {
            bufferMutex.lock();
            sampleCount = 0;
            newSamples = 0;
            bufferMutex.unlock();
            continue;
        }

        bufferMutex.lock();

        //reset window if sampling was interrupted
        if (sampleCount > 0) {
            uint16_t previousIndex =
                (writeIndex + BUFFER_SIZE - 1) % BUFFER_SIZE;

            uint32_t elapsed =
                sample.timestamp -
                motionBuffer[previousIndex].timestamp;

            if (elapsed > 30 || elapsed < 10) {
                sampleCount = 0;
                newSamples = 0;
            }
        }

        //insert sample into circular buffer
        motionBuffer[writeIndex] = sample;

        writeIndex = (writeIndex + 1) % BUFFER_SIZE;

        if (sampleCount < BUFFER_SIZE) {
            sampleCount++;
        }

        if (newSamples < BUFFER_SIZE) {
            newSamples++;
        }

        bufferMutex.unlock();
    }
}

bool startSampling() {
    //initialize motion sensor
    if (!initIMU()) {
        return false;
    }

    //start background thread
    if (sampler.start(samplingThread) != osOK) {
        return false;
    }

    //generate interrupt every 20 ms
    sampleTicker.attach(
        mbed::callback(onSampleTick),
        std::chrono::microseconds(1000000 / SAMPLE_RATE)
    );

    return true;
}

bool getMotionWindow(IMUSample *output) {
    bufferMutex.lock();

    //check if a new complete window is available
    if (sampleCount < BUFFER_SIZE ||
        newSamples < WINDOW_STEP) {

        bufferMutex.unlock();
        return false;
    }

    //copy samples from oldest to newest
    for (uint16_t i = 0; i < BUFFER_SIZE; i++) {
        output[i] =
            motionBuffer[(writeIndex + i) % BUFFER_SIZE];
    }

    newSamples = 0;

    bufferMutex.unlock();

    return true;
}
