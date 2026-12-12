#include "MPU6050.h"
#include "Critical.h"
#include "Delay.h"
#include "Timer.h"
#include "MathUtil.h"
#include <string.h>

#define REG_SAMPLE_RATE 0x19U
#define REG_CONFIG 0x1AU
#define REG_GYRO_CONFIG 0x1BU
#define REG_ACCEL_CONFIG 0x1CU
#define REG_FIFO_ENABLE 0x23U
#define REG_INTERRUPT_CONFIG 0x37U
#define REG_INTERRUPT_ENABLE 0x38U
#define REG_INTERRUPT_STATUS 0x3AU
#define REG_ACCEL_DATA 0x3BU
#define REG_USER_CONTROL 0x6AU
#define REG_POWER_CONTROL1 0x6BU
#define REG_POWER_CONTROL2 0x6CU
#define REG_IDENTITY 0x75U

static const uint8_t configuration[][2] =
{
    { REG_POWER_CONTROL1, 0x01 },
    { REG_POWER_CONTROL2, 0x00 },
    { REG_USER_CONTROL, 0x00 },
    { REG_FIFO_ENABLE, 0x00 },
    { REG_CONFIG, 0x03 },
    { REG_SAMPLE_RATE, 0x04 },
    { REG_GYRO_CONFIG, 0x10 },
    { REG_ACCEL_CONFIG, 0x08 },
    { REG_INTERRUPT_CONFIG, 0x00 },
    { REG_INTERRUPT_ENABLE, 0x01 }
};

static uint8_t MPU6050Valid(const MPU6050* mpu)
{
    return mpu && mpu->bus && (mpu->address == 0x68 || mpu->address == 0x69);
}

static uint8_t MPU6050ValidID(uint8_t id)
{
    return id == 0x68 || id == 0x74;
}

static int16_t MPU6050Decode(const uint8_t* bytes)
{
    uint16_t value = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);

    return value < 32768U ? (int16_t)value : (int16_t)((int32_t)value - 65536);
}

static void MPU6050DecodeRaw(const uint8_t* buffer, MPU6050Raw* data)
{
    data->accelX = MPU6050Decode(&buffer[0]);
    data->accelY = MPU6050Decode(&buffer[2]);
    data->accelZ = MPU6050Decode(&buffer[4]);
    data->temperature = MPU6050Decode(&buffer[6]);
    data->gyroX = MPU6050Decode(&buffer[8]);
    data->gyroY = MPU6050Decode(&buffer[10]);
    data->gyroZ = MPU6050Decode(&buffer[12]);
}

static void MPU6050ConvertData(const MPU6050Raw* raw, MPU6050Data* data)
{
    data->accelX = raw->accelX * (9.80665f / 8192.0f);
    data->accelY = raw->accelY * (9.80665f / 8192.0f);
    data->accelZ = raw->accelZ * (9.80665f / 8192.0f);
    data->temperature = raw->temperature / 340.0f + 36.53f;
    data->gyroX = raw->gyroX * (MATH_DEG_TO_RAD / 32.8f);
    data->gyroY = raw->gyroY * (MATH_DEG_TO_RAD / 32.8f);
    data->gyroZ = raw->gyroZ * (MATH_DEG_TO_RAD / 32.8f);
}

uint8_t MPU6050GetID(const MPU6050* mpu, uint8_t* id)
{
    uint8_t value;

    if (!MPU6050Valid(mpu) || !id)
        return 0;

    if (!I2CBusReadArray(mpu->bus, mpu->address, REG_IDENTITY, &value, 1))
        return 0;

    *id = value;
    return 1;
}

uint8_t MPU6050Init(MPU6050* mpu)
{
    uint8_t id;
    uint8_t value;
    uint8_t index;

    if (!mpu)
        return 0;

    mpu->whoAmI = 0;
    mpu->diag = 1U;
    mpu->isInitialized = 0;
    mpu->isBusy = 0;
    mpu->isDataReady = 0;
    mpu->isError = 0;
    mpu->sampleTick = 0;
    memset(mpu->rxBuffer, 0, sizeof(mpu->rxBuffer));

    if (!MPU6050Valid(mpu) || !I2CBusInit(mpu->bus))
        return 0;

    if (!MPU6050GetID(mpu, &id))
        return 0;

    mpu->whoAmI = id;
    if (!MPU6050ValidID(id))
    {
        mpu->diag = 3U;
        return 0;
    }

    mpu->diag = 4U;
    if (!I2CBusWriteByte(mpu->bus, mpu->address, REG_POWER_CONTROL1, 0x80))
        return 0;

    DelayMs(100);
    if (!I2CBusReadArray(mpu->bus, mpu->address, REG_POWER_CONTROL1, &value, 1) || (value & 0x80))
        return 0;

    for (index = 0; index < sizeof(configuration) / sizeof(configuration[0]); index++)
    {
        if (!I2CBusWriteByte(mpu->bus, mpu->address, configuration[index][0], configuration[index][1]))
            return 0;

        if (!I2CBusReadArray(mpu->bus, mpu->address, configuration[index][0], &value, 1) || value != configuration[index][1])
            return 0;
    }

    DelayMs(100);
    if (!MPU6050GetID(mpu, &id) || !MPU6050ValidID(id))
        return 0;

    mpu->diag = 0;
    mpu->isInitialized = 1;
    return 1;
}

uint8_t MPU6050Recover(MPU6050* mpu)
{
    if (!MPU6050Valid(mpu))
        return 0;

    mpu->isInitialized = 0;
    if (!I2CBusReset(mpu->bus))
        return 0;
    return MPU6050Init(mpu);
}

uint8_t MPU6050CheckReady(const MPU6050* mpu, uint8_t* isReady)
{
    uint8_t status;

    if (!isReady)
        return 0;

    *isReady = 0;
    if (!MPU6050Valid(mpu) || !mpu->isInitialized)
        return 0;

    if (!I2CBusReadArray(mpu->bus, mpu->address, REG_INTERRUPT_STATUS, &status, 1))
        return 0;

    *isReady = (status & 0x01) != 0;
    return 1;
}

uint8_t MPU6050ReadRaw(const MPU6050* mpu, MPU6050Raw* data)
{
    uint8_t buffer[14];
    MPU6050Raw sample;

    if (!MPU6050Valid(mpu) || !mpu->isInitialized || !data)
        return 0;

    if (!I2CBusReadArray(mpu->bus, mpu->address, REG_ACCEL_DATA, buffer, sizeof(buffer)))
        return 0;

    MPU6050DecodeRaw(buffer, &sample);
    *data = sample;
    return 1;
}

uint8_t MPU6050ReadData(const MPU6050* mpu, MPU6050Data* data)
{
    MPU6050Raw raw;
    MPU6050Data sample;

    if (!data || !MPU6050ReadRaw(mpu, &raw))
        return 0;

    MPU6050ConvertData(&raw, &sample);
    *data = sample;
    return 1;
}

uint8_t MPU6050StartRead(MPU6050* mpu)
{
    uint32_t primask;

    if (!MPU6050Valid(mpu) || !mpu->isInitialized)
        return 0;

    primask = CriticalEnter();
    if (mpu->isBusy)
    {
        CriticalExit(primask);
        return 0;
    }
    mpu->isBusy = 1;
    CriticalExit(primask);

    if (!I2CBusReadArrayAsync(mpu->bus, mpu->address, REG_INTERRUPT_STATUS, mpu->rxBuffer, sizeof(mpu->rxBuffer)))
    {
        primask = CriticalEnter();
        mpu->isBusy = 0;
        CriticalExit(primask);
        return 0;
    }

    return 1;
}

uint8_t MPU6050ResetRead(MPU6050* mpu)
{
    uint32_t primask;
    uint8_t isReady;

    if (!MPU6050Valid(mpu) || !mpu->isInitialized)
        return 0;

    isReady = I2CBusReset(mpu->bus);
    primask = CriticalEnter();
    mpu->isBusy = 0;
    mpu->isDataReady = 0;
    mpu->isError = 0;
    CriticalExit(primask);
    return isReady;
}

uint8_t MPU6050TakeData(MPU6050* mpu, MPU6050Data* data, uint32_t* tick)
{
    uint8_t buffer[15];
    uint32_t sampleTick;
    uint32_t primask;
    MPU6050Raw raw;

    if (!MPU6050Valid(mpu) || !mpu->isInitialized || !data)
        return 0;

    primask = CriticalEnter();
    if (!mpu->isDataReady)
    {
        CriticalExit(primask);
        return 0;
    }
    memcpy(buffer, mpu->rxBuffer, sizeof(buffer));
    sampleTick = mpu->sampleTick;
    mpu->isDataReady = 0;
    CriticalExit(primask);

    if ((buffer[0] & 0x01U) == 0)
        return 0;

    MPU6050DecodeRaw(&buffer[1], &raw);
    MPU6050ConvertData(&raw, data);
    if (tick)
        *tick = sampleTick;
    return 1;
}

uint8_t MPU6050TakeError(MPU6050* mpu)
{
    uint8_t isError;
    uint32_t primask;

    if (!mpu)
        return 0;

    primask = CriticalEnter();
    isError = mpu->isError;
    mpu->isError = 0;
    CriticalExit(primask);
    return isError;
}

void MPU6050OnRx(MPU6050* mpu)
{
    if (!mpu)
        return;

    mpu->sampleTick = TimerGetTick();
    mpu->isDataReady = 1;
    mpu->isBusy = 0;
}

void MPU6050OnError(MPU6050* mpu)
{
    if (!mpu)
        return;

    mpu->isError = 1;
    mpu->isDataReady = 0;
    mpu->isBusy = 0;
}
