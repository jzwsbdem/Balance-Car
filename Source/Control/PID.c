#include "PID.h"
#include <math.h>

static float PIDClamp(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;

    if (value > maximum)
        return maximum;

    return value;
}

static uint8_t PIDConfigValid(const PID* pid)
{
    return isfinite(pid->kP) && isfinite(pid->kI) && isfinite(pid->kD) &&
           isfinite(pid->outputMin) && isfinite(pid->outputMax) &&
           isfinite(pid->integralMin) && isfinite(pid->integralMax) &&
           pid->outputMin <= pid->outputMax && pid->integralMin <= pid->integralMax;
}

uint8_t PIDInit(PID* pid, float kP, float kI, float kD,
                float outputMin, float outputMax, float integralMin, float integralMax)
{
    if (!pid)
        return 0;

    *pid = (PID){0};
    pid->kP = kP;
    pid->kI = kI;
    pid->kD = kD;
    pid->outputMin = outputMin;
    pid->outputMax = outputMax;
    pid->integralMin = integralMin;
    pid->integralMax = integralMax;

    if (!PIDConfigValid(pid))
        return 0;

    pid->initialized = 1;
    PIDReset(pid);

    return 1;
}

void PIDReset(PID* pid)
{
    if (!pid)
        return;

    pid->integral = 0.0f;
    pid->previousFeedback = 0.0f;
    pid->hasPrevious = 0;
    pid->output = 0.0f;

    if (pid->initialized && PIDConfigValid(pid))
    {
        if (pid->kI != 0.0f)
            pid->integral = PIDClamp(0.0f, pid->integralMin, pid->integralMax);

        pid->output = PIDClamp(0.0f, pid->outputMin, pid->outputMax);
    }
}

float PIDCalculate(PID* pid, float target, float feedback, float dt)
{
    float error, proportional, derivative = 0.0f;
    float previousIntegral, integral, base, output;

    if (!pid || !pid->initialized)
        return 0.0f;

    if (!PIDConfigValid(pid) || !isfinite(target) || !isfinite(feedback) ||
        !isfinite(dt) || dt <= 0.0f || !isfinite(pid->integral) ||
        (pid->hasPrevious && !isfinite(pid->previousFeedback)))
        return pid->output;

    error = target - feedback;
    proportional = pid->kP * error;

    if (pid->hasPrevious && pid->kD != 0.0f)
        derivative = -pid->kD * ((feedback - pid->previousFeedback) / dt);

    if (!isfinite(error) || !isfinite(proportional) || !isfinite(derivative))
        return pid->output;

    previousIntegral = pid->kI == 0.0f ? 0.0f :
        PIDClamp(pid->integral, pid->integralMin, pid->integralMax);
    integral = previousIntegral;

    if (pid->kI != 0.0f)
    {
        integral += pid->kI * error * dt;

        if (!isfinite(integral))
            return pid->output;

        integral = PIDClamp(integral, pid->integralMin, pid->integralMax);
    }

    base = proportional + derivative;
    output = base + integral;

    if (!isfinite(base) || !isfinite(output))
        return pid->output;

    if (output > pid->outputMax && integral > previousIntegral)
        integral = PIDClamp(pid->outputMax - base, previousIntegral, integral);
    else if (output < pid->outputMin && integral < previousIntegral)
        integral = PIDClamp(pid->outputMin - base, integral, previousIntegral);

    output = base + integral;

    if (!isfinite(output))
        return pid->output;

    pid->integral = integral;
    pid->previousFeedback = feedback;
    pid->hasPrevious = 1;
    pid->output = PIDClamp(output, pid->outputMin, pid->outputMax);

    return pid->output;
}
