#pragma once
#include <stdint.h>

typedef struct
{
    float x;
    float y;
    float yaw;
    float distance;
    uint8_t isValid;
}
NavigatorPose;

typedef struct
{
    NavigatorPose pose;
    float baseYaw;
    float lastPosition;
    float lastYaw;
    uint8_t isInitialized;
}
Navigator;

void NavigatorReset(Navigator* nav, float odoPosition, float worldYaw);
uint8_t NavigatorUpdate(Navigator* nav, float odoPosition, float worldYaw);
uint8_t NavigatorCorrect(Navigator* nav, float refX, float refY, float alpha);
uint8_t NavigatorCorrectYaw(Navigator* nav, float refLocalYaw, float alpha);
float NavigatorDistanceTo(const Navigator* nav, float targetX, float targetY);
float NavigatorHeadingTo(const Navigator* nav, float targetX, float targetY);
