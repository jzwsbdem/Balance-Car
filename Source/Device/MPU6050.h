#pragma once
#include "I2CBus.h"

typedef struct
{
    const I2CBus* bus;
    uint8_t address;
    uint8_t whoAmI;
    uint8_t diag;
    uint8_t isInitialized;
    uint8_t rxBuffer[15];
    volatile uint8_t isBusy;
    volatile uint8_t isDataReady;
    volatile uint8_t isError;
    volatile uint32_t sampleTick;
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
uint8_t MPU6050Recover(MPU6050* mpu);

uint8_t MPU6050GetID(const MPU6050* mpu, uint8_t* id);
uint8_t MPU6050ReadRaw(const MPU6050* mpu, MPU6050Raw* data);
uint8_t MPU6050ReadData(const MPU6050* mpu, MPU6050Data* data);

uint8_t MPU6050CheckReady(const MPU6050* mpu, uint8_t* isReady);

uint8_t MPU6050StartRead(MPU6050* mpu);
uint8_t MPU6050ResetRead(MPU6050* mpu);
uint8_t MPU6050TakeData(MPU6050* mpu, MPU6050Data* data, uint32_t* tick);
uint8_t MPU6050TakeError(MPU6050* mpu);
void MPU6050OnRx(MPU6050* mpu);
void MPU6050OnError(MPU6050* mpu);
