#include "Odometry.h"
#include "MathUtil.h"

uint8_t OdometryInit(Odometry* odometry, const OdometryConfig* config)
{
    float leftDistancePerCount;
    float rightDistancePerCount;

    if (!odometry)
        return 0;

    odometry->isInitialized = 0;
    odometry->data.isValid = 0;

    if (!config || !isfinite(config->leftWheelDiameter) || config->leftWheelDiameter <= 0.0f || !isfinite(config->rightWheelDiameter) || config->rightWheelDiameter <= 0.0f)
        return 0;

    if (!isfinite(config->leftCountsPerRev) || config->leftCountsPerRev <= 0.0f || !isfinite(config->rightCountsPerRev) || config->rightCountsPerRev <= 0.0f)
        return 0;

    if (!isfinite(config->wheelTrack) || config->wheelTrack <= 0.0f)
        return 0;

    leftDistancePerCount = MATH_PI * (config->leftWheelDiameter / config->leftCountsPerRev);
    rightDistancePerCount = MATH_PI * (config->rightWheelDiameter / config->rightCountsPerRev);

    if (!isfinite(leftDistancePerCount) || leftDistancePerCount <= 0.0f || !isfinite(rightDistancePerCount) || rightDistancePerCount <= 0.0f)
        return 0;

    odometry->leftDistancePerCount = leftDistancePerCount;
    odometry->rightDistancePerCount = rightDistancePerCount;
    odometry->wheelTrack = config->wheelTrack;
    odometry->isInitialized = 1;
    OdometryReset(odometry);
    return 1;
}

void OdometryReset(Odometry* odometry)
{
    if (!odometry)
        return;

    odometry->data = (OdometryData){0};
}

uint8_t OdometryUpdate(Odometry* odometry, int32_t leftDelta, int32_t rightDelta, float dt)
{
    OdometryData data;
    float leftDistance;
    float rightDistance;

    if (!odometry)
        return 0;

    odometry->data.isValid = 0;

    if (!odometry->isInitialized || !isfinite(dt) || dt <= 0.0f)
        return 0;

    leftDistance = leftDelta * odometry->leftDistancePerCount;
    rightDistance = rightDelta * odometry->rightDistancePerCount;
    data.leftSpeed = leftDistance / dt;
    data.rightSpeed = rightDistance / dt;
    data.distance = leftDistance * 0.5f + rightDistance * 0.5f;
    data.speed = data.distance / dt;
    data.position = odometry->data.position + data.distance;
    data.deltaYaw = (rightDistance - leftDistance) / odometry->wheelTrack;
    data.yawRate = data.deltaYaw / dt;

    if (!isfinite(data.leftSpeed) || !isfinite(data.rightSpeed) || !isfinite(data.speed) || !isfinite(data.distance) || !isfinite(data.position) || !isfinite(data.deltaYaw) || !isfinite(data.yawRate))
        return 0;

    data.isValid = 1;
    odometry->data = data;
    return 1;
}
