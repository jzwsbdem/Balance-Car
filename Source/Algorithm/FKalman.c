#include "FKalman.h"
#include "MathUtil.h"

static uint8_t FKalmanConfigValid(const FKalman* filter)
{
    return filter && isfinite(filter->qAngle) && filter->qAngle >= 0.0f &&
        isfinite(filter->qBias) && filter->qBias >= 0.0f &&
        isfinite(filter->rAngle) && filter->rAngle > 0.0f;
}

uint8_t FKalmanInit(FKalman* filter, float initialAngle)
{
    if (!FKalmanConfigValid(filter) || !isfinite(initialAngle))
        return 0;

    *filter = (FKalman)
    {
        .qAngle = filter->qAngle,
        .qBias = filter->qBias,
        .rAngle = filter->rAngle,
        .angle = MathWrapAngle(initialAngle),
        .covariance = { { filter->rAngle, 0.0f }, { 0.0f, 0.0f } },
        .isInitialized = 1
    };
    return 1;
}

uint8_t FKalmanReset(FKalman* filter, float initialAngle)
{
    if (!filter || !filter->isInitialized)
        return 0;

    return FKalmanInit(filter, initialAngle);
}

uint8_t FKalmanUpdate(FKalman* filter, float referenceAngle, float angleRate, float dt, uint8_t useReference)
{
    float angle;
    float bias;
    float p00;
    float p01;
    float p11;
    float biasNoise;
    float innovation;
    float innovationVariance;
    float angleGain;
    float biasGain;

    if (!FKalmanConfigValid(filter) || !filter->isInitialized ||
        !isfinite(angleRate) || !isfinite(dt) || dt <= 0.0f ||
        (useReference && !isfinite(referenceAngle)))
        return 0;

    bias = filter->bias;
    angle = filter->angle + (angleRate - bias) * dt;



    biasNoise = filter->qBias * dt;
    p00 = filter->covariance[0][0] - dt * (filter->covariance[0][1] + filter->covariance[1][0]) +
        dt * dt * (filter->covariance[1][1] + biasNoise / 3.0f) + filter->qAngle * dt;
    p01 = filter->covariance[0][1] - dt * (filter->covariance[1][1] + biasNoise * 0.5f);
    p11 = filter->covariance[1][1] + biasNoise;

    if (!isfinite(angle) || !isfinite(bias) || !isfinite(p00) || !isfinite(p01) || !isfinite(p11))
        return 0;
    angle = MathWrapAngle(angle);

    if (useReference)
    {
        innovationVariance = p00 + filter->rAngle;
        if (!isfinite(innovationVariance) || innovationVariance <= 0.0f)
            return 0;

        innovation = MathWrapAngle(MathWrapAngle(referenceAngle) - angle);
        angleGain = p00 / innovationVariance;
        biasGain = p01 / innovationVariance;
        angle += angleGain * innovation;
        bias += biasGain * innovation;


        p11 -= biasGain * p01;
        p00 = filter->rAngle * angleGain;
        p01 = filter->rAngle * biasGain;
    }

    if (!isfinite(angle) || !isfinite(bias) || !isfinite(p00) || !isfinite(p01) ||
        !isfinite(p11) || p00 < 0.0f || p11 < 0.0f)
        return 0;

    filter->angle = MathWrapAngle(angle);
    filter->bias = bias;
    filter->covariance[0][0] = p00;
    filter->covariance[0][1] = p01;
    filter->covariance[1][0] = p01;
    filter->covariance[1][1] = p11;
    return 1;
}
