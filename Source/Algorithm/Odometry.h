#pragma once
#include <stdint.h>

typedef struct
{
    float leftWheelDiameter;
    float rightWheelDiameter;
    float leftCountsPerRev;
    float rightCountsPerRev;
    float wheelTrack;
}
OdometryConfig;

typedef struct
{
    float leftSpeed;
    float rightSpeed;
    float speed;
    float distance;
    float position;
    float yawRate;
    float deltaYaw;
    uint8_t isValid;
}
OdometryData;

typedef struct
{
    float leftDistancePerCount;
    float rightDistancePerCount;
    float wheelTrack;
    OdometryData data;
    uint8_t isInitialized;
}
Odometry;

uint8_t OdometryInit(Odometry* odometry, const OdometryConfig* config);
void OdometryReset(Odometry* odometry);
uint8_t OdometryUpdate(Odometry* odometry, int32_t leftDelta, int32_t rightDelta, float dt);
