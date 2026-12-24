#include "Navigator.h"
#include "MathUtil.h"

void NavigatorReset(Navigator* nav, float odoPosition, float worldYaw)
{
    if (!nav)
        return;

    *nav = (Navigator){0};
    if (!isfinite(odoPosition) || !isfinite(worldYaw))
        return;

    nav->baseYaw = worldYaw;
    nav->lastPosition = odoPosition;
    nav->lastYaw = 0.0f;
    nav->pose.isValid = 1;
    nav->isInitialized = 1;
}

uint8_t NavigatorUpdate(Navigator* nav, float odoPosition, float worldYaw)
{
    float deltaS;
    float localYaw;
    float midYaw;
    float nextX;
    float nextY;
    float nextDistance;

    if (!nav || !nav->isInitialized)
        return 0;

    nav->pose.isValid = 0;

    if (!isfinite(odoPosition) || !isfinite(worldYaw))
        return 0;

    deltaS = odoPosition - nav->lastPosition;
    localYaw = worldYaw - nav->baseYaw;
    midYaw = nav->lastYaw + 0.5f * (localYaw - nav->lastYaw);

    nextX = nav->pose.x + deltaS * cosf(midYaw);
    nextY = nav->pose.y + deltaS * sinf(midYaw);
    nextDistance = nav->pose.distance + fabsf(deltaS);

    if (!isfinite(nextX) || !isfinite(nextY) || !isfinite(localYaw) || !isfinite(nextDistance))
        return 0;

    nav->lastPosition = odoPosition;
    nav->lastYaw = localYaw;
    nav->pose.x = nextX;
    nav->pose.y = nextY;
    nav->pose.yaw = localYaw;
    nav->pose.distance = nextDistance;
    nav->pose.isValid = 1;
    return 1;
}

uint8_t NavigatorCorrect(Navigator* nav, float refX, float refY, float alpha)
{
    float nextX;
    float nextY;

    if (!nav || !nav->isInitialized || !nav->pose.isValid)
        return 0;

    if (!isfinite(refX) || !isfinite(refY) || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f)
        return 0;

    nextX = nav->pose.x + alpha * (refX - nav->pose.x);
    nextY = nav->pose.y + alpha * (refY - nav->pose.y);
    if (!isfinite(nextX) || !isfinite(nextY))
        return 0;

    nav->pose.x = nextX;
    nav->pose.y = nextY;
    return 1;
}

uint8_t NavigatorCorrectYaw(Navigator* nav, float refLocalYaw, float alpha)
{
    float error;
    float delta;

    if (!nav || !nav->isInitialized || !nav->pose.isValid)
        return 0;

    if (!isfinite(refLocalYaw) || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f)
        return 0;

    error = MathWrapAngle(nav->pose.yaw - refLocalYaw);
    delta = alpha * error;
    if (!isfinite(delta))
        return 0;

    nav->baseYaw += delta;
    nav->lastYaw -= delta;
    nav->pose.yaw -= delta;
    return 1;
}

float NavigatorDistanceTo(const Navigator* nav, float targetX, float targetY)
{
    float dist;

    if (!nav || !nav->isInitialized || !nav->pose.isValid || !isfinite(targetX) || !isfinite(targetY))
        return 0.0f;

    dist = hypotf(targetX - nav->pose.x, targetY - nav->pose.y);
    return isfinite(dist) ? dist : 0.0f;
}

float NavigatorHeadingTo(const Navigator* nav, float targetX, float targetY)
{
    float dx;
    float dy;
    float heading;

    if (!nav || !nav->isInitialized || !nav->pose.isValid || !isfinite(targetX) || !isfinite(targetY))
        return 0.0f;

    dx = targetX - nav->pose.x;
    dy = targetY - nav->pose.y;
    if (dx == 0.0f && dy == 0.0f)
        return nav->baseYaw + nav->pose.yaw;

    heading = nav->baseYaw + atan2f(dy, dx);
    return isfinite(heading) ? heading : (nav->baseYaw + nav->pose.yaw);
}
