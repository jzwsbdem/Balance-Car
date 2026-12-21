#pragma once
#include "Anchor.h"
#include "Balance.h"
#include "Estimator.h"
#include "Steering.h"
#include "Indicator.h"
#include "Scheduler.h"
#include "MathUtil.h"
#include <math.h>

#define MOTION_DEFAULT_GOAL_DECEL 0.35f

typedef struct
{
    uint32_t sinceMs;
    uint8_t isTiming;
}
MotionSettle;

typedef struct
{
    float brakeDistance;
    float entrySpeed;
}
MotionParking;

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

static inline float MotionParkApproach(MotionParking* parking, float speed, float actualSpeed, float remaining,
                                       float margin, float decel, float approachSpeed)
{
    if (parking->brakeDistance <= 0.0f)
    {
        actualSpeed = fmaxf(0.0f, actualSpeed);
        float distance = fmaxf(margin, actualSpeed * (0.5f * actualSpeed / decel + 0.10f));
        if (remaining >= distance || distance <= 0.0f)
            return speed;

        parking->brakeDistance = distance;
        parking->entrySpeed = fmaxf(approachSpeed, fminf(speed, actualSpeed));
    }

    float progress = MathClamp(remaining / parking->brakeDistance, 0.0f, 1.0f);
    return fminf(speed, fmaxf(approachSpeed, parking->entrySpeed * sqrtf(progress)));
}

static inline float MotionParkDecel(float decel, const BalanceData* balance)
{
    float speed = fmaxf(fabsf(balance->currentSpeed), fabsf(balance->targetSpeed));
    return decel * (0.35f + 0.65f * MathClamp(speed / 0.10f, 0.0f, 1.0f));
}

static inline float MotionParkSteering(float previousDuty)
{
    return fabsf(previousDuty) > 0.05f ? previousDuty * 0.85f : 0.0f;
}

static inline uint8_t MotionParkIsSettled(MotionSettle* settle, const EstimatorData* input,
                                          float speedEps, uint32_t now, uint32_t duration)
{
    float midPitch;
    if (!BalanceGetMidPitchDeg(&midPitch) || fabsf(BalanceGet()->targetSpeed) > speedEps ||
        fabsf(input->attitude.pitch - MATH_DEG2RAD(midPitch)) > MATH_DEG2RAD(3.0f))
    {
        settle->isTiming = 0;
        return 0;
    }
    return MotionIsSettled(settle, input->odometry.speed, speedEps, now, duration);
}

static inline float MotionCapturePosition(Anchor* anchor, float positionM, uint32_t nowMs, uint8_t* isPositionSet)
{
    AnchorCapture(anchor, positionM, nowMs);
    *isPositionSet = 1;
    return anchor->target;
}

static inline void MotionCaptureHeading(Steering* steering, float yaw, uint32_t nowMs, uint32_t* lastTick)
{
    SteeringReset(steering);
    SteeringSetYawTarget(steering, yaw);
    *lastTick = nowMs;
}

static inline float MotionCapturePose(Anchor* anchor, Steering* steering, const EstimatorData* input,
                                      uint32_t nowMs, uint32_t* lastTick, uint8_t* isPositionSet)
{
    MotionCaptureHeading(steering, input->attitude.yaw, nowMs, lastTick);
    return MotionCapturePosition(anchor, input->odometry.position, nowMs, isPositionSet);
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

static inline uint8_t MotionHoldPose(Anchor* anchor, Steering* steering, const EstimatorData* input,
                                    uint32_t nowMs, uint32_t* lastTick, float* targetSpeed, float* steeringDuty)
{
    uint32_t elapsed = nowMs - *lastTick;
    SteeringInput steerInput = { input->attitude.yaw, input->attitude.yawRate };

    if (elapsed)
    {
        *lastTick = nowMs;
        if (steering->data.mode != steeringYawHold || !SteeringUpdate(steering, &steerInput, elapsed * 0.001f))
            return 0;
    }
    return AnchorUpdate(anchor, input->odometry.position, nowMs) &&
        MotionCommand(anchor->pid.output, steering->data.outputDuty, targetSpeed, steeringDuty);
}
