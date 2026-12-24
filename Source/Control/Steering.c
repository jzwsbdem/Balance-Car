#include "Steering.h"
#include "MathUtil.h"
#include <float.h>

#define STEERING_MAX_YAW_RATE 5.0f
#define STEERING_MAX_DUTY 30.0f
#define STEERING_MAX_INTEGRAL_DUTY 12.0f
#define STEERING_DEFAULT_YAW_KP 2.5f
#define STEERING_DEFAULT_RATE_KP 4.0f
#define STEERING_MAX_KP 20.0f
#define STEERING_MAX_KI 20.0f
#define STEERING_MAX_KD 5.0f
#define STEERING_MAX_FEED_FORWARD 20.0f
#define STEERING_ACCELERATION_TAU 0.04f
#define STEERING_RATE_ERROR_LIMIT (FLT_MAX / 1e9f)

static float sharedYawKp = STEERING_DEFAULT_YAW_KP;
static PIDGains sharedRateGains = { .kp = STEERING_DEFAULT_RATE_KP };
static float sharedRateFeedForward = 0.0f;

float SteeringWrapAngle(float angle)
{
    return MathWrapAngle(angle);
}

uint8_t SteeringInit(Steering* steering)
{
    if (!steering)
        return 0;

    steering->isInitialized = 0;
    steering->yawPID = (PID){
        .kp = sharedYawKp,
        .outputLimit = STEERING_MAX_YAW_RATE,
        .integralLimit = STEERING_MAX_YAW_RATE
    };
    steering->ratePID = (PID){
        .kp = sharedRateGains.kp,
        .ki = sharedRateGains.ki,
        .kd = sharedRateGains.kd,
        .outputLimit = STEERING_MAX_DUTY,
        .integralLimit = STEERING_MAX_INTEGRAL_DUTY
    };

    if (!PIDInit(&steering->yawPID) || !PIDInit(&steering->ratePID) ||
        !FLowPassInit(&steering->accelerationFilter, STEERING_ACCELERATION_TAU, 0.0f))
        return 0;

    steering->isInitialized = 1;
    SteeringReset(steering);
    return 1;
}

void SteeringReset(Steering* steering)
{
    if (!steering)
        return;

    PIDReset(&steering->yawPID);
    PIDReset(&steering->ratePID);
    steering->hasRateSample = 0;
    steering->data = (SteeringData){0};
    steering->data.mode = steeringOff;
}

void SteeringSetOff(Steering* steering)
{
    if (!steering || !steering->isInitialized)
        return;

    SteeringReset(steering);
}

uint8_t SteeringSetYawTarget(Steering* steering, float targetYaw)
{
    if (!steering || !steering->isInitialized || !isfinite(targetYaw))
        return 0;

    if (steering->data.mode != steeringYawHold)
    {
        PIDReset(&steering->yawPID);
        PIDReset(&steering->ratePID);
    }

    steering->data.mode = steeringYawHold;
    steering->data.targetYaw = targetYaw;
    return 1;
}

uint8_t SteeringSetYawRateTarget(Steering* steering, float targetYawRate)
{
    return isfinite(targetYawRate) &&
        SteeringSetYawRateCommand(steering, MathClamp(targetYawRate, -STEERING_MAX_YAW_RATE, STEERING_MAX_YAW_RATE));
}

uint8_t SteeringSetYawRateCommand(Steering* steering, float targetYawRate)
{
    if (!steering || !steering->isInitialized || !isfinite(targetYawRate))
        return 0;

    if (steering->data.mode != steeringYawRate)
        PIDReset(&steering->ratePID);
    else if ((targetYawRate > 0.0f) != (steering->data.targetYawRate > 0.0f) ||
        (targetYawRate < 0.0f) != (steering->data.targetYawRate < 0.0f))
        steering->ratePID.integral = 0.0f;

    steering->data.mode = steeringYawRate;
    steering->data.targetYawRate = targetYawRate;
    return 1;
}

uint8_t SteeringSetYawRateBrake(Steering* steering)
{
    if (!steering || !steering->isInitialized)
        return 0;

    if (steering->data.mode != steeringYawBrake)
        PIDReset(&steering->ratePID);

    steering->data.mode = steeringYawBrake;
    steering->data.targetYawRate = 0.0f;
    return 1;
}

uint8_t SteeringGetSharedYawKp(float* value)
{
    if (!value)
        return 0;

    *value = sharedYawKp;
    return 1;
}

uint8_t SteeringSetSharedYawKp(float value)
{
    if (!isfinite(value) || value < 0.0f || value > STEERING_MAX_KP)
        return 0;

    sharedYawKp = value;
    return 1;
}

uint8_t SteeringGetSharedRateKp(float* value)
{
    if (!value)
        return 0;

    *value = sharedRateGains.kp;
    return 1;
}

uint8_t SteeringSetSharedRateKp(float value)
{
    PIDGains gains = sharedRateGains;
    gains.kp = value;
    return SteeringSetSharedRateGains(gains);
}

PIDGains SteeringGetSharedRateGains()
{
    return sharedRateGains;
}

uint8_t SteeringSetSharedRateGains(PIDGains gains)
{
    if (!isfinite(gains.kp) || gains.kp < 0.0f || gains.kp > STEERING_MAX_KP ||
        !isfinite(gains.ki) || gains.ki < 0.0f || gains.ki > STEERING_MAX_KI ||
        !isfinite(gains.kd) || gains.kd < 0.0f || gains.kd > STEERING_MAX_KD)
        return 0;

    sharedRateGains = gains;
    return 1;
}

float SteeringGetSharedRateFeedForward()
{
    return sharedRateFeedForward;
}

uint8_t SteeringSetSharedRateFeedForward(float value)
{
    if (!isfinite(value) || value < 0.0f || value > STEERING_MAX_FEED_FORWARD)
        return 0;

    sharedRateFeedForward = value;
    return 1;
}

uint8_t SteeringUpdate(Steering* steering, const SteeringInput* input, float dt)
{
    float targetRate;
    float rateError;
    float rateAcceleration = 0.0f;
    float yawError = 0.0f;

    if (!steering || !steering->isInitialized)
        return 0;

    steering->yawPID.kp = sharedYawKp;
    steering->data.isValid = 0;

    if (!input || !isfinite(input->yaw) || !isfinite(input->yawRate) || !isfinite(dt) || dt <= 0.0f)
    {
        steering->hasRateSample = 0;
        steering->data.outputDuty = 0.0f;
        return 0;
    }

    if (sharedRateGains.kd != 0.0f && steering->hasRateSample)
    {
        rateAcceleration = (input->yawRate - steering->data.currentYawRate) / dt;
        if (!FLowPassUpdate(&steering->accelerationFilter, rateAcceleration, dt))
        {
            steering->hasRateSample = 0;
            steering->data.outputDuty = 0.0f;
            return 0;
        }
        rateAcceleration = steering->accelerationFilter.value;
    }
    else
        FLowPassReset(&steering->accelerationFilter, 0.0f);
    steering->hasRateSample = sharedRateGains.kd != 0.0f;
    steering->data.currentYaw = input->yaw;
    steering->data.currentYawRate = input->yawRate;

    if (steering->data.mode == steeringOff)
    {
        steering->data.yawError = 0.0f;
        steering->data.targetYawRate = 0.0f;
        steering->data.outputDuty = 0.0f;
        steering->data.isValid = 1;
        return 1;
    }

    if (steering->data.mode == steeringYawHold)
    {
        yawError = SteeringWrapAngle(steering->data.targetYaw - input->yaw);
        if (!PIDUpdate(&steering->yawPID, yawError, input->yawRate, dt))
        {
            steering->data.outputDuty = 0.0f;
            return 0;
        }
        targetRate = steering->yawPID.output;
        steering->data.targetYawRate = targetRate;
    }
    else
    {
        targetRate = steering->data.targetYawRate;
    }

    float rateKi = steering->data.mode == steeringYawBrake ? 0.0f : sharedRateGains.ki;
    if (steering->ratePID.ki != rateKi)
        steering->ratePID.integral = 0.0f;
    rateError = MathClamp(targetRate - input->yawRate, -STEERING_RATE_ERROR_LIMIT, STEERING_RATE_ERROR_LIMIT);
    if (!PIDSetGains(&steering->ratePID, sharedRateGains.kp, rateKi, sharedRateGains.kd) ||
        !PIDUpdate(&steering->ratePID, rateError, rateAcceleration, dt))
    {
        steering->data.outputDuty = 0.0f;
        return 0;
    }

    steering->data.yawError = yawError;
    steering->data.outputDuty = MathClamp(steering->ratePID.output + sharedRateFeedForward * targetRate,
        -STEERING_MAX_DUTY, STEERING_MAX_DUTY);
    steering->data.isValid = 1;
    return 1;
}
