#pragma once
#include "Navigator.h"
#include <stdint.h>

#define RECORDER_MAX_POINTS 512U
#define RECORDER_WARN_POINTS (RECORDER_MAX_POINTS * 9U / 10U)


typedef struct
{
    float x;
    float y;
    float yaw;
    float distance;
}
RecorderPoint;

typedef struct
{
    float targetX;
    float targetY;
    float targetHeading;
    float remainingDist;
    float crossTrackError;
    uint16_t cursor;
    uint8_t isReached;
    uint8_t isTurn;
    float stopDistance;
    uint8_t isValid;
}
RecorderOutput;

typedef struct
{
    RecorderPoint points[RECORDER_MAX_POINTS];
    uint16_t count;
    uint16_t cursor;
    float stepDistance;
    uint8_t isFull;
    uint8_t isInitialized;
    uint8_t isTurning;
}
Recorder;

uint8_t RecorderInit(Recorder* recorder, float stepDistance);
void RecorderClear(Recorder* recorder);
uint8_t RecorderAppend(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped);
uint8_t RecorderFinish(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped);
void RecorderResetFollow(Recorder* recorder);
uint8_t RecorderFollow(Recorder* recorder, const NavigatorPose* pose, float lookahead, float goalRadius, RecorderOutput* out);
