#include "FComplementary.h"
#include "MathUtil.h"

uint8_t FComplementaryInit(FComplementary* filter, float tau, float initialAngle)
{
    if (!filter || !isfinite(tau) || tau <= 0.0f || !isfinite(initialAngle))
        return 0;

    filter->tau = tau;
    filter->angle = MathWrapAngle(initialAngle);
    filter->isInitialized = 1;

    return 1;
}

uint8_t FComplementaryReset(FComplementary* filter, float initialAngle)
{
    if (!filter || !filter->isInitialized || !isfinite(initialAngle))
        return 0;

    filter->angle = MathWrapAngle(initialAngle);

    return 1;
}

uint8_t FComplementaryUpdate(FComplementary* filter, float referenceAngle, float angleRate, float dt, float referenceWeight)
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

    if (!isfinite(referenceWeight) || referenceWeight < 0.0f || referenceWeight > 1.0f)
        return 0;

    if (referenceWeight > 0.0f && !isfinite(referenceAngle))
        return 0;

    predictedAngle = filter->angle + angleRate * dt;
    if (!isfinite(predictedAngle))
        return 0;

    predictedAngle = MathWrapAngle(predictedAngle);
    angle = predictedAngle;

    if (referenceWeight > 0.0f)
    {
        denominator = filter->tau + dt;

        if (!isfinite(denominator))
            return 0;

        alpha = filter->tau / denominator;
        referenceAngle = MathWrapAngle(referenceAngle);
        difference = MathWrapAngle(referenceAngle - predictedAngle);

        angle = predictedAngle + referenceWeight * (1.0f - alpha) * difference;
    }

    if (!isfinite(angle))
        return 0;

    filter->angle = MathWrapAngle(angle);

    return 1;
}
