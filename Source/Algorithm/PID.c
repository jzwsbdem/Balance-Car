#include "PID.h"
#include <math.h>

static float PIDLimit(float value, float limit)
{
    if (value > limit)
        return limit;

    if (value < -limit)
        return -limit;

    return value;
}

static uint8_t PIDConfigValid(const PID* pid)
{
    if (!pid)
        return 0;

    if (!isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd))
        return 0;

    if (!isfinite(pid->outputLimit) || !isfinite(pid->integralLimit))
        return 0;

    return pid->outputLimit > 0 && pid->integralLimit >= 0;
}

uint8_t PIDInit(PID* pid)
{
    if (!PIDConfigValid(pid))
        return 0;

    PIDReset(pid);
    pid->isIntegralEnabled = 1;
    return 1;
}

void PIDReset(PID* pid)
{
    if (!pid)
        return;

    pid->integral = 0.0f;
    pid->output = 0.0f;
}

void PIDSetIntegralEnabled(PID* pid, uint8_t isEnabled)
{
    if (!pid)
        return;

    pid->isIntegralEnabled = isEnabled != 0;
}

uint8_t PIDSetGains(PID* pid, float kp, float ki, float kd)
{
    if (!pid || !isfinite(kp) || !isfinite(ki) || !isfinite(kd))
        return 0;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    if (ki == 0.0f)
        pid->integral = 0.0f;

    return 1;
}

uint8_t PIDGetGains(const PID* pid, PIDGains* gains)
{
    if (!pid || !gains || !isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd))
        return 0;

    *gains = (PIDGains){ pid->kp, pid->ki, pid->kd };
    return 1;
}

uint8_t PIDSetLimits(PID* pid, float outputLimit, float integralLimit)
{
    if (!pid || !isfinite(outputLimit) || !isfinite(integralLimit))
        return 0;

    if (outputLimit <= 0.0f || integralLimit < 0.0f)
        return 0;

    if (!isfinite(pid->integral) || !isfinite(pid->output))
        return 0;

    pid->outputLimit = outputLimit;
    pid->integralLimit = integralLimit;
    pid->integral = PIDLimit(pid->integral, integralLimit);
    pid->output = PIDLimit(pid->output, outputLimit);

    return 1;
}

uint8_t PIDUpdate(PID* pid, float error, float feedbackRate, float dt)
{
    float p;
    float i;
    float d;
    float previousIntegral;
    float base;
    float output;

    if (!PIDConfigValid(pid))
        return 0;

    if (!isfinite(error) || !isfinite(feedbackRate) || !isfinite(dt) || dt <= 0.0f)
        return 0;

    if (!isfinite(pid->integral))
        return 0;

    p = pid->kp * error;
    d = -pid->kd * feedbackRate;

    if (!isfinite(p) || !isfinite(d))
        return 0;

    previousIntegral = 0.0f;
    i = 0.0f;

    if (pid->ki != 0.0f)
    {
        previousIntegral = PIDLimit(pid->integral, pid->integralLimit);
        i = previousIntegral;

        if (pid->isIntegralEnabled)
            i += pid->ki * error * dt;

        if (!isfinite(i))
            return 0;

        i = PIDLimit(i, pid->integralLimit);
    }

    base = p + d;
    output = base + i;

    if (!isfinite(base) || !isfinite(output))
        return 0;

    if (output > pid->outputLimit && i > previousIntegral)
        i = fmaxf(previousIntegral, fminf(i, pid->outputLimit - base));
    else if (output < -pid->outputLimit && i < previousIntegral)
        i = fminf(previousIntegral, fmaxf(i, -pid->outputLimit - base));

    output = base + i;

    if (!isfinite(output))
        return 0;

    pid->integral = i;
    pid->output = PIDLimit(output, pid->outputLimit);

    return 1;
}
