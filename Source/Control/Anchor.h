#pragma once
#include "PID.h"
#include <stdint.h>



typedef struct
{
    PID pid;
    float target;
    uint32_t tick;
}
Anchor;

uint8_t AnchorInit(Anchor* anchor);
void AnchorCapture(Anchor* anchor, float position, uint32_t now);
uint8_t AnchorUpdate(Anchor* anchor, float position, uint32_t now);
uint8_t AnchorGetGains(PIDGains* gains);
uint8_t AnchorSetGains(float kp, float ki, float kd);
float AnchorGetSpeedLimit();
uint8_t AnchorSetSpeedLimit(float limit);
