#pragma once
#include "MathUtil.h"

#define TRACK_STRAIGHT_LENGTH_M 1.00f
#define TRACK_ARC_RADIUS_M 0.40f
#define TRACK_WIDTH_M (2.0f * TRACK_ARC_RADIUS_M)
#define TRACK_ARC_ANGLE_RAD MATH_PI
#define TRACK_ARC_LENGTH_M (TRACK_ARC_ANGLE_RAD * TRACK_ARC_RADIUS_M)
#define TRACK_DIAGONAL_INWARD_BIAS_M 0.025f

typedef struct
{
    float a2;
    float a3;
    float a4;
    float a5;
    float length;
}
TrackDiagonal;

typedef struct
{
    float x;
    float y;
    float heading;
    float curvature;
    float u;
}
TrackDiagonalPoint;

static inline void TrackDiagonalEval(const TrackDiagonal* diagonal, float u, float* y, float* dy, float* d2y)
{
    u = MathClamp(u, 0.0f, 1.0f);
    *y = ((diagonal->a5 * u + diagonal->a4) * u + diagonal->a3) * u * u * u + diagonal->a2 * u * u;
    *dy = (((5.0f * diagonal->a5 * u + 4.0f * diagonal->a4) * u + 3.0f * diagonal->a3) * u + 2.0f * diagonal->a2) * u;
    *d2y = ((20.0f * diagonal->a5 * u + 12.0f * diagonal->a4) * u + 6.0f * diagonal->a3) * u + 2.0f * diagonal->a2;
}

static inline TrackDiagonal TrackDiagonalCalculate()
{
    float width = TRACK_WIDTH_M - TRACK_DIAGONAL_INWARD_BIAS_M;
    float endCurvature = TRACK_STRAIGHT_LENGTH_M * TRACK_STRAIGHT_LENGTH_M / TRACK_ARC_RADIUS_M;
    TrackDiagonal diagonal =
    {
        .a2 = -0.5f * endCurvature,
        .a3 = -10.0f * width + 2.0f * endCurvature,
        .a4 = 15.0f * width - 2.5f * endCurvature,
        .a5 = -6.0f * width + endCurvature,
        .length = 0.0f
    };
    float previousY = 0.0f;
    const uint16_t steps = 100U;
    float stepX = TRACK_STRAIGHT_LENGTH_M / (float)steps;

    for (uint16_t i = 1U; i <= steps; i++)
    {
        float y, dy, d2y;
        TrackDiagonalEval(&diagonal, (float)i / (float)steps, &y, &dy, &d2y);
        diagonal.length += hypotf(stepX, y - previousY);
        previousY = y;
    }
    return diagonal;
}

static inline TrackDiagonalPoint TrackDiagonalProject(const TrackDiagonal* diagonal, float x, float y,
                                                      float direction, float leadDistance)
{
    float lengthX = TRACK_STRAIGHT_LENGTH_M;
    float u = MathClamp((direction > 0.0f ? x : lengthX - x) / lengthX, 0.0f, 1.0f);
    float dxDu = direction * lengthX;
    float yc, dy, d2y, xc;

    for (uint8_t iter = 0; iter < 2U; iter++)
    {
        TrackDiagonalEval(diagonal, u, &yc, &dy, &d2y);
        xc = direction > 0.0f ? u * lengthX : lengthX - u * lengthX;
        float num = (xc - x) * dxDu + (yc - y) * dy;
        float den = dxDu * dxDu + dy * dy;
        if (den > 1e-6f)
            u = MathClamp(u - num / den, 0.0f, 1.0f);
    }

    TrackDiagonalEval(diagonal, u, &yc, &dy, &d2y);
    xc = direction > 0.0f ? u * lengthX : lengthX - u * lengthX;

    float uCurv = u;
    if (leadDistance > 0.0f && diagonal->length > 0.0f)
        uCurv = MathClamp(u + leadDistance / diagonal->length, 0.0f, 1.0f);

    float yLead, dyLead, d2yLead;
    TrackDiagonalEval(diagonal, uCurv, &yLead, &dyLead, &d2yLead);
    float invDs = 1.0f / hypotf(lengthX, dyLead);
    float curvature = direction * d2yLead * invDs * invDs * invDs;

    return (TrackDiagonalPoint){
        .x = xc,
        .y = yc,
        .heading = atan2f(dy, dxDu),
        .curvature = curvature,
        .u = u
    };
}
