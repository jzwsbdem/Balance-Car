#include "Steering.h"
#include "MathUtil.h"

#define STEERING_MAX_YAW_RATE 3.0f
#define STEERING_MAX_DUTY 12.0f
#define STEERING_DEFAULT_YAW_KP 2.5f
#define STEERING_DEFAULT_RATE_KP 4.0f
#define STEERING_DEFAULT_RATE_KI 0.0f
#define STEERING_DEFAULT_RATE_KD 0.0f
#define STEERING_MAX_KP 20.0f

static float sharedYawKp = STEERING_DEFAULT_YAW_KP;
static float sharedRateKp = STEERING_DEFAULT_RATE_KP;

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
        .kp = sharedRateKp,
        .ki = STEERING_DEFAULT_RATE_KI,
        .kd = STEERING_DEFAULT_RATE_KD,
        .outputLimit = STEERING_MAX_DUTY,
        .integralLimit = STEERING_MAX_DUTY * 0.5f
    };

    if (!PIDInit(&steering->yawPID) || !PIDInit(&steering->ratePID))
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
    if (!steering || !steering->isInitialized || !isfinite(targetYawRate))
        return 0;

    if (targetYawRate > STEERING_MAX_YAW_RATE)
        targetYawRate = STEERING_MAX_YAW_RATE;
    if (targetYawRate < -STEERING_MAX_YAW_RATE)
        targetYawRate = -STEERING_MAX_YAW_RATE;

    if (steering->data.mode != steeringYawRate)
        PIDReset(&steering->ratePID);

    steering->data.mode = steeringYawRate;
    steering->data.targetYawRate = targetYawRate;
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

    *value = sharedRateKp;
    return 1;
}

uint8_t SteeringSetSharedRateKp(float value)
{
    if (!isfinite(value) || value < 0.0f || value > STEERING_MAX_KP)
        return 0;

    sharedRateKp = value;
    return 1;
}

uint8_t SteeringUpdate(Steering* steering, const SteeringInput* input, float dt)
{
    float targetRate;
    float yawError = 0.0f;

    if (!steering || !steering->isInitialized)
        return 0;

    steering->yawPID.kp = sharedYawKp;
    steering->ratePID.kp = sharedRateKp;
    steering->data.isValid = 0;

    if (!input || !isfinite(input->yaw) || !isfinite(input->yawRate) || !isfinite(dt) || dt <= 0.0f)
    {
        steering->data.outputDuty = 0.0f;
        return 0;
    }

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

    if (!PIDUpdate(&steering->ratePID, targetRate - input->yawRate, 0.0f, dt))
    {
        steering->data.outputDuty = 0.0f;
        return 0;
    }

    steering->data.yawError = yawError;
    steering->data.outputDuty = steering->ratePID.output;
    steering->data.isValid = 1;
    return 1;
}
