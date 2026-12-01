#pragma once
#include "I2CBus.h"

typedef struct
{
    const I2CBus* bus;
    uint8_t address;
    uint8_t isInitialized;
}
MPU6050;

typedef struct
{
    int16_t accelX;
    int16_t accelY;
    int16_t accelZ;
    int16_t temperature;
    int16_t gyroX;
    int16_t gyroY;
    int16_t gyroZ;
}
MPU6050Raw;

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;
    float temperature;
    float gyroX;
    float gyroY;
    float gyroZ;
}
MPU6050Data;

uint8_t MPU6050Init(MPU6050* mpu);

uint8_t MPU6050GetID(const MPU6050* mpu, uint8_t* id);
uint8_t MPU6050ReadRaw(const MPU6050* mpu, MPU6050Raw* data);
uint8_t MPU6050ReadData(const MPU6050* mpu, MPU6050Data* data);

uint8_t MPU6050CheckReady(const MPU6050* mpu, uint8_t* isReady);
