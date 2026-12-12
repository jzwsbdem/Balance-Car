#pragma once
#include "Anchor.h"
#include "Balance.h"
#include "Indicator.h"
#include "Scheduler.h"
#include <math.h>

typedef struct
{
    uint32_t sinceMs;
    uint8_t isTiming;
}
MotionSettle;

static inline float MotionApproachSpeed(float speed, float remaining, float margin, float approachSpeed)
{
    if (margin <= 0.0f || remaining >= margin)
        return speed;
    approachSpeed = fminf(approachSpeed, speed);
    return approachSpeed + fmaxf(0.0f, remaining) / margin * (speed - approachSpeed);
}

static inline uint8_t MotionIsSettled(MotionSettle* settle, float speedMps,
                                      float limitMps, uint32_t nowMs, uint32_t durationMs)
{
    if (fabsf(speedMps) > limitMps)
    {
        settle->isTiming = 0;
        return 0;
    }
    if (!settle->isTiming)
    {
        settle->isTiming = 1;
        settle->sinceMs = nowMs;
    }
    return nowMs - settle->sinceMs >= durationMs;
}

static inline float MotionCapturePosition(Anchor* anchor, float positionM, uint32_t nowMs, uint8_t* isPositionSet)
{
    AnchorCapture(anchor, positionM, nowMs);
    *isPositionSet = 1;
    return anchor->target;
}

static inline void MotionStopOnFault(TaskFunction task)
{
    if (BalanceGet()->state != balanceFault)
        BalanceStop();
    IndicatorStop();
    TaskUnregister(task);
}

static inline uint8_t MotionCommand(float speedMps, float dutyPercent, float* targetSpeed, float* steeringDuty)
{
    if (!BalanceSetSpeed(speedMps) || !BalanceSetSteering(dutyPercent))
        return 0;
    *targetSpeed = speedMps;
    *steeringDuty = dutyPercent;
    return 1;
}

static inline uint8_t MotionHold(Anchor* anchor, float positionM, uint32_t nowMs,
                                 float* targetSpeed, float* steeringDuty)
{
    return AnchorUpdate(anchor, positionM, nowMs) &&
        MotionCommand(anchor->pid.output, 0.0f, targetSpeed, steeringDuty);
}
