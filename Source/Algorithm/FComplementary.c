#include "FComplementary.h"
#include <math.h>

#define PI 3.14159265358979323846f
#define TWO_PI (2.0f * PI)

static float FComplementaryWrap(float angle)
{
    angle = fmodf(angle, TWO_PI);

    if (angle >= PI)
        angle -= TWO_PI;
    else if (angle < -PI)
        angle += TWO_PI;

    return angle;
}

uint8_t FComplementaryInit(FComplementary* filter, float tau, float initialAngle)
{
    if (!filter || !isfinite(tau) || tau <= 0.0f || !isfinite(initialAngle))
        return 0;

    filter->tau = tau;
    filter->angle = FComplementaryWrap(initialAngle);
    filter->isInitialized = 1;

    return 1;
}

uint8_t FComplementaryReset(FComplementary* filter, float initialAngle)
{
    if (!filter || !filter->isInitialized || !isfinite(initialAngle))
        return 0;

    filter->angle = FComplementaryWrap(initialAngle);

    return 1;
}

uint8_t FComplementaryUpdate(FComplementary* filter, float referenceAngle, float angleRate, float dt, uint8_t useReference)
{
    float predictedAngle;
    float difference;
    float denominator;
    float alpha;
    float angle;

    if (!filter || !filter->isInitialized)
        return 0;

    if (!isfinite(angleRate) || !isfinite(dt) || dt <= 0.0f)
        return 0;

    if (useReference && !isfinite(referenceAngle))
        return 0;

    predictedAngle = filter->angle + angleRate * dt;

    predictedAngle = FComplementaryWrap(predictedAngle);
    angle = predictedAngle;

    if (useReference)
    {
        denominator = filter->tau + dt;

        if (!isfinite(denominator))
            return 0;

        alpha = filter->tau / denominator;
        referenceAngle = FComplementaryWrap(referenceAngle);
        difference = FComplementaryWrap(referenceAngle - predictedAngle);

        angle = predictedAngle + (1.0f - alpha) * difference;
    }

    if (!isfinite(angle))
        return 0;

    filter->angle = FComplementaryWrap(angle);

    return 1;
}
