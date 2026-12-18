#pragma once
#include "Attitude.h"
#include "Odometry.h"
#include <stdint.h>

typedef struct
{
    AttitudeData attitude;
    OdometryData odometry;
    uint32_t sampleTick;
    uint8_t isFault;
}
EstimatorData;

#define ESTIMATOR_MIN_DIAMETER 0.020f
#define ESTIMATOR_MAX_DIAMETER 0.200f
#define ESTIMATOR_MIN_TRACK 0.050f
#define ESTIMATOR_MAX_TRACK 0.500f
#define ESTIMATOR_MIN_COUNTS 1.0f
#define ESTIMATOR_MAX_COUNTS 60000.0f

uint8_t EstimatorInit();
OdometryConfig EstimatorGetConfig();

uint8_t EstimatorSetConfig(const OdometryConfig* next);
uint8_t EstimatorSetPitchSource(PitchSource source);
uint8_t EstimatorRecover();
uint8_t EstimatorCheckReady();
void EstimatorResetOdometry();
void EstimatorResetYaw();
void EstimatorTask();
const EstimatorData* EstimatorGet();
