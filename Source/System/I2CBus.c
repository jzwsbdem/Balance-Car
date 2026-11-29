#include "I2CBus.h"
#include "Delay.h"

enum
{
    i2cDefaultTimeoutMs = 5
};

static uint8_t I2CBusSoftValid(const I2CBus* bus)
{
    return bus && bus->sclPort && bus->sclPin && bus->sdaPort && bus->sdaPin;
}

static uint32_t I2CBusGetTimeout(const I2CBus* bus)
{
    return (bus && bus->timeoutMs > 0) ? bus->timeoutMs : i2cDefaultTimeoutMs;
}

static void I2CBusSoftDelay(const I2CBus* bus)
{
    if (bus->delayUs > 0)
        DelayUs(bus->delayUs);
}

static void I2CBusWriteSCL(const I2CBus* bus, uint8_t value)
{
    HAL_GPIO_WritePin(bus->sclPort, bus->sclPin, value ? GPIO_PIN_SET : GPIO_PIN_RESET);
    I2CBusSoftDelay(bus);
}

static void I2CBusWriteSDA(const I2CBus* bus, uint8_t value)
{
    HAL_GPIO_WritePin(bus->sdaPort, bus->sdaPin, value ? GPIO_PIN_SET : GPIO_PIN_RESET);
    I2CBusSoftDelay(bus);
}

uint8_t I2CBusInit(const I2CBus* bus)
{
    if (!bus)
        return 0;

    if (bus->handle)
        return 1;

    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusWriteSDA(bus, 1);
    I2CBusWriteSCL(bus, 1);
    return 1;
}

uint8_t I2CBusProbe(const I2CBus* bus, uint8_t address)
{
    uint8_t acknowledged;

    if (!bus || address > 0x7FU)
        return 0;

    if (bus->handle)
        return HAL_I2C_IsDeviceReady(bus->handle, (uint16_t)(address << 1), 1, I2CBusGetTimeout(bus)) == HAL_OK;

    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    acknowledged = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    I2CBusSoftStop(bus);

    return acknowledged;
}

uint8_t I2CBusWriteByte(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t data)
{
    return I2CBusWriteArray(bus, address, reg, &data, 1);
}

uint8_t I2CBusWriteArray(const I2CBus* bus, uint8_t address, uint8_t reg, const uint8_t* data, uint16_t length)
{
    uint16_t i;
    uint8_t ok;

    if (!bus || address > 0x7FU || (!data && length > 0))
        return 0;

    if (bus->handle)
    {
        return HAL_I2C_Mem_Write(bus->handle, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
                                 (uint8_t*)data, length, I2CBusGetTimeout(bus)) == HAL_OK;
    }

    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    ok = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    if (ok)
        ok = I2CBusSoftSendByte(bus, reg);

    for (i = 0; ok && i < length; i++)
        ok = I2CBusSoftSendByte(bus, data[i]);

    I2CBusSoftStop(bus);
    return ok;
}

uint8_t I2CBusReadArray(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)
{
    uint16_t i;
    uint8_t ok;

    if (!bus || address > 0x7FU || !buffer || length == 0)
        return 0;

    if (bus->handle)
    {
        return HAL_I2C_Mem_Read(bus->handle, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
                                buffer, length, I2CBusGetTimeout(bus)) == HAL_OK;
    }

    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    ok = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    if (ok)
        ok = I2CBusSoftSendByte(bus, reg);

    if (ok)
    {
        I2CBusSoftStart(bus);
        ok = I2CBusSoftSendByte(bus, (uint8_t)((address << 1) | 0x01U));
    }

    if (ok)
    {
        for (i = 0; i < length; i++)
            buffer[i] = I2CBusSoftReceiveByte(bus, i + 1U < length);
    }

    I2CBusSoftStop(bus);
    return ok;
}

void I2CBusSoftStart(const I2CBus* bus)
{
    I2CBusWriteSDA(bus, 1);
    I2CBusWriteSCL(bus, 1);
    I2CBusWriteSDA(bus, 0);
    I2CBusWriteSCL(bus, 0);
}

void I2CBusSoftStop(const I2CBus* bus)
{
    I2CBusWriteSDA(bus, 0);
    I2CBusWriteSCL(bus, 1);
    I2CBusWriteSDA(bus, 1);
}

uint8_t I2CBusSoftSendByte(const I2CBus* bus, uint8_t value)
{
    uint8_t i;
    uint8_t acknowledged;

    for (i = 0; i < 8; i++)
    {
        I2CBusWriteSDA(bus, (value & (0x80U >> i)) != 0);
        I2CBusWriteSCL(bus, 1);
        I2CBusWriteSCL(bus, 0);
    }

    I2CBusWriteSDA(bus, 1);
    I2CBusWriteSCL(bus, 1);
    acknowledged = HAL_GPIO_ReadPin(bus->sdaPort, bus->sdaPin) == GPIO_PIN_RESET;
    I2CBusWriteSCL(bus, 0);

    return acknowledged;
}

uint8_t I2CBusSoftReceiveByte(const I2CBus* bus, uint8_t ack)
{
    uint8_t i;
    uint8_t value = 0;

    I2CBusWriteSDA(bus, 1);
    for (i = 0; i < 8; i++)
    {
        I2CBusWriteSCL(bus, 1);
        if (HAL_GPIO_ReadPin(bus->sdaPort, bus->sdaPin) == GPIO_PIN_SET)
            value |= (uint8_t)(0x80U >> i);
        I2CBusWriteSCL(bus, 0);
    }

    I2CBusWriteSDA(bus, ack ? 0 : 1);
    I2CBusWriteSCL(bus, 1);
    I2CBusWriteSCL(bus, 0);
    I2CBusWriteSDA(bus, 1);

    return value;
}
