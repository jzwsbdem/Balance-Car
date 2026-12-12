#pragma once
#include "Greyscale.h"
#include "FMedian.h"
#include <stdint.h>

typedef struct
{
    uint8_t darkThreshold;
    uint8_t minContrast;
    uint8_t lostFrames;
    uint8_t useDigitalFallback;
}
TrackerConfig;

typedef struct
{
    float position;
    float confidence;
    float lastPosition;
    uint8_t activeCount;
    uint8_t isLineDetected;
    uint8_t isLost;
    uint8_t isValid;
}
TrackerData;

typedef struct
{
    TrackerConfig config;
    TrackerData data;
    FMedian positionFilter;
    uint8_t lostCount;
    uint8_t isInitialized;
}
Tracker;

uint8_t TrackerInit(Tracker* track, const TrackerConfig* config);
void TrackerReset(Tracker* track);
uint8_t TrackerUpdate(Tracker* track, const GreyscaleData* input);

typedef enum
{
    trackerCorrectionKp,
    trackerCorrectionKd,
    trackerCorrectionGainCount
}
TrackerCorrectionGain;


uint8_t TrackerGetCorrectionGain(TrackerCorrectionGain id, float* value);
uint8_t TrackerSetCorrectionGain(TrackerCorrectionGain id, float value);
float TrackerUpdateCorrection(Tracker* tracker, const GreyscaleData* grey, uint32_t* lastLineTickMs);
