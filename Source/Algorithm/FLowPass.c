#include "FLowPass.h"
#include <math.h>

uint8_t FLowPassInit(FLowPass* filter, float tau, float initialValue)
{
    if (!filter || !isfinite(tau) || tau <= 0.0f || !isfinite(initialValue))
        return 0;

    filter->tau = tau;
    filter->value = initialValue;
    filter->isInitialized = 1;
    return 1;
}

uint8_t FLowPassReset(FLowPass* filter, float initialValue)
{
    if (!filter || !filter->isInitialized || !isfinite(initialValue))
        return 0;

    filter->value = initialValue;
    return 1;
}

uint8_t FLowPassUpdate(FLowPass* filter, float input, float dt)
{
    float denominator;
    float alpha;
    float value;

    if (!filter || !filter->isInitialized || !isfinite(input) || !isfinite(dt) || dt <= 0.0f)
        return 0;

    denominator = filter->tau + dt;
    if (!isfinite(denominator) || filter->tau <= 0.0f)
        return 0;

    alpha = dt / denominator;
    value = (1.0f - alpha) * filter->value + alpha * input;
    if (!isfinite(value))
        return 0;

    filter->value = value;
    return 1;
}
