#pragma once
#include "MathUtil.h"



#define TRACK_STRAIGHT_LENGTH_M 1.00f
#define TRACK_ARC_RADIUS_M 0.40f
#define TRACK_WIDTH_M (2.0f * TRACK_ARC_RADIUS_M)
#define TRACK_ARC_ANGLE_RAD MATH_PI
#define TRACK_ARC_LENGTH_M (TRACK_ARC_ANGLE_RAD * TRACK_ARC_RADIUS_M)

typedef struct
{
    float tangentX;
    float tangentY;
    float tangentSlope;
    float length;
}
TrackDiagonal;

static inline TrackDiagonal TrackDiagonalCalculate()
{
    float sine = TRACK_WIDTH_M / TRACK_STRAIGHT_LENGTH_M;
    float cosine = sqrtf(1.0f - sine * sine);
    return (TrackDiagonal){
        .tangentX = TRACK_ARC_RADIUS_M * sine,
        .tangentY = -TRACK_ARC_RADIUS_M * (1.0f - cosine),
        .tangentSlope = -sine / cosine,
        .length = TRACK_STRAIGHT_LENGTH_M * cosine + 2.0f * TRACK_ARC_RADIUS_M * asinf(sine)
    };
}

static inline float TrackDiagonalY(const TrackDiagonal* diagonal, float x)
{
    float radius = TRACK_ARC_RADIUS_M;
    if (x < diagonal->tangentX)
        return sqrtf(radius * radius - x * x) - radius;
    if (x <= TRACK_STRAIGHT_LENGTH_M - diagonal->tangentX)
        return diagonal->tangentY + diagonal->tangentSlope * (x - diagonal->tangentX);

    x = TRACK_STRAIGHT_LENGTH_M - x;
    return -radius - sqrtf(radius * radius - x * x);
}
