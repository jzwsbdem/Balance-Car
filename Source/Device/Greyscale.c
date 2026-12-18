#include "Greyscale.h"
#include "Delay.h"
#include "Scheduler.h"
#include "Timer.h"
#include <stddef.h>

#define CMD_PING 0xAAU
#define CMD_VERSION 0xC1U
#define CMD_DIGITAL 0xDDU
#define CMD_ANALOG 0xB0U
#define CMD_CHANNEL_ENABLE 0xCEU
#define CMD_NORMALIZE 0xCFU
#define CMD_ERROR 0xDEU

#define PING_REPLY 0x66U
#define PING_MAX_RETRIES 3U
#define PING_RETRY_DELAY_MS 5U
#define NORMALIZE_MIN_VERSION 0x36U
#define CHANNEL_MASK 0xFFU
#define GREYSCALE_PERIOD_MS 20U
#define GREYSCALE_STAGE_MS 5U
#define GREYSCALE_MAX_FAILS 3U

static const Greyscale* activeSensor;
static GreyscaleData cachedData;
static uint8_t failCount;
static uint8_t isAnalogPending;
static uint8_t isErrorPending;
static uint32_t sampleStartTick;
static GreyscaleData pendingSample;

static uint8_t GreyscaleValid(const Greyscale* sensor)
{
    return sensor && sensor->bus && sensor->address > 0 && sensor->address <= 0x7FU;
}

uint8_t GreyscaleInit(Greyscale* sensor)
{
    uint8_t value = 0;
    uint8_t attempt;
    uint8_t isPingOk = 0;

    activeSensor = NULL;
    cachedData = (GreyscaleData){0};
    failCount = 0;
    isAnalogPending = 0;
    isErrorPending = 0;

    if (!sensor)
        return 0;

    sensor->isInitialized = 0;
    sensor->isNormalized = 0;
    sensor->version = 0;
    sensor->initLines = 0;
    sensor->pingStage = 0;
    sensor->pingReply = 0;
    sensor->versionStage = 0;

    if (!GreyscaleValid(sensor) || !I2CBusInit(sensor->bus))
        return 0;

    sensor->initLines = (HAL_GPIO_ReadPin(sensor->bus->sdaPort, sensor->bus->sdaPin) == GPIO_PIN_SET) |
        ((HAL_GPIO_ReadPin(sensor->bus->sclPort, sensor->bus->sclPin) == GPIO_PIN_SET) << 1);
    for (attempt = 0; attempt < PING_MAX_RETRIES; attempt++)
    {
        sensor->pingReply = 0;
        if (I2CBusReadArrayTrace(sensor->bus, sensor->address, CMD_PING, &sensor->pingReply, 1,
            &sensor->pingStage) && sensor->pingReply == PING_REPLY)
        {
            isPingOk = 1;
            break;
        }
        if (attempt + 1U < PING_MAX_RETRIES)
            DelayMs(PING_RETRY_DELAY_MS);
    }

    if (!isPingOk)
        return 0;

    if (!I2CBusReadArrayTrace(sensor->bus, sensor->address, CMD_VERSION, &value, 1, &sensor->versionStage))
        return 0;

    sensor->version = value;

    if (!I2CBusWriteByte(sensor->bus, sensor->address, CMD_CHANNEL_ENABLE, CHANNEL_MASK))
        return 0;

    if (!I2CBusReadArray(sensor->bus, sensor->address, CMD_CHANNEL_ENABLE, &value, 1) || value != CHANNEL_MASK)
        return 0;

    if (sensor->version >= NORMALIZE_MIN_VERSION)
    {
        if (!I2CBusWriteByte(sensor->bus, sensor->address, CMD_NORMALIZE, CHANNEL_MASK))
            return 0;

        if (!I2CBusReadArray(sensor->bus, sensor->address, CMD_NORMALIZE, &value, 1) || value != CHANNEL_MASK)
            return 0;

        sensor->isNormalized = 1;
    }

    sensor->isInitialized = 1;
    activeSensor = sensor;
    sampleStartTick = TimerGetTick() - GREYSCALE_PERIOD_MS;
    if (!TaskRegister(GREYSCALE_STAGE_MS, GreyscaleTask))
    {
        activeSensor = NULL;
        sensor->isInitialized = 0;
        return 0;
    }

    return 1;
}

void GreyscaleTask()
{
    uint32_t now;

    if (!activeSensor || !activeSensor->isInitialized)
        return;

    now = TimerGetTick();
    if (isErrorPending)
    {
        isErrorPending = 0;
        if (!GreyscaleReadError(activeSensor, &cachedData.error))
            cachedData.error = 0xFFU;
        return;
    }

    if (isAnalogPending)
    {
        isAnalogPending = 0;
        if (now - sampleStartTick < GREYSCALE_PERIOD_MS &&
            GreyscaleReadDigital(activeSensor, &pendingSample.digital))
        {
            pendingSample.error = 0;
            pendingSample.frame = cachedData.frame + 1U;
            cachedData = pendingSample;
            failCount = 0;
            return;
        }
    }
    else
    {
        if (now - sampleStartTick < GREYSCALE_PERIOD_MS)
            return;
        sampleStartTick = now;
        if (GreyscaleReadData(activeSensor, &pendingSample))
        {
            pendingSample.tick = sampleStartTick;
            isAnalogPending = 1;
            return;
        }
    }

    if (failCount < GREYSCALE_MAX_FAILS)
    {
        failCount++;
        if (failCount == GREYSCALE_MAX_FAILS)
        {
            cachedData.isValid = 0;
            isErrorPending = 1;
        }
    }
}

const GreyscaleData* GreyscaleGetData()
{
    return &cachedData;
}

uint8_t GreyscaleReadData(const Greyscale* sensor, GreyscaleData* data)
{
    if (!data)
        return 0;

    data->isValid = 0;

    if (!GreyscaleValid(sensor) || !sensor->isInitialized)
        return 0;

    if (!I2CBusReadArray(sensor->bus, sensor->address, CMD_ANALOG, data->values, GREYSCALE_CHANNEL_COUNT))
        return 0;

    data->isValid = 1;
    return 1;
}

uint8_t GreyscaleReadDigital(const Greyscale* sensor, uint8_t* value)
{
    if (!GreyscaleValid(sensor) || !sensor->isInitialized || !value)
        return 0;

    return I2CBusReadArray(sensor->bus, sensor->address, CMD_DIGITAL, value, 1);
}

uint8_t GreyscaleReadError(const Greyscale* sensor, uint8_t* error)
{
    if (!GreyscaleValid(sensor) || !sensor->isInitialized || !error)
        return 0;

    return I2CBusReadArray(sensor->bus, sensor->address, CMD_ERROR, error, 1);
}
