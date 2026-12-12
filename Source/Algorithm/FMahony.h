#pragma once
#include <stdint.h>

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;
    float gyroX;
    float gyroY;
    float gyroZ;
}
FMahonyInput;

typedef struct
{
    float kp;  
    float ki;  
    float quaternion[4];  
    float integral[3];  
    float roll;
    float pitch;
    float yaw;
    uint8_t isInitialized;
}
FMahony;


uint8_t FMahonyInit(FMahony* filter, float roll, float pitch, float yaw);
uint8_t FMahonyReset(FMahony* filter, float roll, float pitch, float yaw);




uint8_t FMahonyUpdate(FMahony* filter, const FMahonyInput* input, float dt, float referenceWeight);
