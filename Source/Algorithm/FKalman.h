#pragma once
#include <stdint.h>

typedef struct
{
    float qAngle;  
    float qBias;  
    float rAngle;  
    float angle;  
    float bias;  
    float covariance[2][2];  
    uint8_t isInitialized;
}
FKalman;


uint8_t FKalmanInit(FKalman* filter, float initialAngle);
uint8_t FKalmanReset(FKalman* filter, float initialAngle);


uint8_t FKalmanUpdate(FKalman* filter, float referenceAngle, float angleRate, float dt, uint8_t useReference);
