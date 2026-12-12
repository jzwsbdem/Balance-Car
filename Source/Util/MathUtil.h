#pragma once
#include <math.h>

#define MATH_PI 3.14159265358979323846f
#define MATH_TWO_PI (2.0f * MATH_PI)
#define MATH_HALF_PI (0.5f * MATH_PI)
#define MATH_DEG_TO_RAD (MATH_PI / 180.0f)
#define MATH_RAD_TO_DEG (180.0f / MATH_PI)

#define MATH_DEG2RAD(deg) ((deg) * MATH_DEG_TO_RAD)
#define MATH_RAD2DEG(rad) ((rad) * MATH_RAD_TO_DEG)

static inline float MathClamp(float value, float minValue, float maxValue)
{
    if (value < minValue)
        return minValue;
    if (value > maxValue)
        return maxValue;
    return value;
}

static inline float MathWrapAngle(float angle)
{
    if (!isfinite(angle))
        return 0.0f;

    angle = fmodf(angle, MATH_TWO_PI);
    if (angle >= MATH_PI)
        angle -= MATH_TWO_PI;
    else if (angle < -MATH_PI)
        angle += MATH_TWO_PI;
    return angle;
}
