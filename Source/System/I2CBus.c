#include "I2CBus.h"
#include "Delay.h"
#include "Critical.h"

#define I2C_DEFAULT_TIMEOUT_MS 5U
#define I2C_SOFT_STRETCH_TIMEOUT_US 100U

static uint8_t I2CBusSoftValid(const I2CBus* bus)
{
    return bus && bus->sclPort && bus->sclPin && bus->sdaPort && bus->sdaPin;
}

static uint32_t I2CBusGetTimeout(const I2CBus* bus)
{
    return (bus->timeoutMs > 0) ? bus->timeoutMs : I2C_DEFAULT_TIMEOUT_MS;
}

static void I2CBusSoftDelay(const I2CBus* bus)
{
    if (bus->delayUs > 0)
        DelayUs(bus->delayUs);
}

static void I2CBusWaitSCLHigh(const I2CBus* bus)
{
    uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
    uint32_t start;
    uint32_t timeoutCycles;

    if (!cyclesPerUs)
        return;

    start = DelayGetCycleCount();
    timeoutCycles = cyclesPerUs * I2C_SOFT_STRETCH_TIMEOUT_US;
    while (HAL_GPIO_ReadPin(bus->sclPort, bus->sclPin) == GPIO_PIN_RESET)
    {
        if ((uint32_t)(DelayGetCycleCount() - start) >= timeoutCycles)
            break;
    }
}

static void I2CBusWriteSCL(const I2CBus* bus, uint8_t isHigh)
{
    HAL_GPIO_WritePin(bus->sclPort, bus->sclPin, isHigh ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (isHigh)
        I2CBusWaitSCLHigh(bus);
    I2CBusSoftDelay(bus);
}

static void I2CBusWriteSDA(const I2CBus* bus, uint8_t isHigh)
{
    HAL_GPIO_WritePin(bus->sdaPort, bus->sdaPin, isHigh ? GPIO_PIN_SET : GPIO_PIN_RESET);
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
    uint8_t isAcknowledged;

    if (!bus || address > 0x7FU)
        return 0;

    if (bus->handle)
        return HAL_I2C_IsDeviceReady(bus->handle, (uint16_t)(address << 1), 1, I2CBusGetTimeout(bus)) == HAL_OK;

    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    isAcknowledged = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    I2CBusSoftStop(bus);

    return isAcknowledged;
}

uint8_t I2CBusWriteByte(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t data)
{
    return I2CBusWriteArray(bus, address, reg, &data, 1);
}

uint8_t I2CBusWriteArray(const I2CBus* bus, uint8_t address, uint8_t reg, const uint8_t* data, uint16_t length)
{
    uint16_t i;
    uint8_t isSuccess;

    if (!bus || address > 0x7FU || (!data && length > 0))
        return 0;

    if (bus->handle)
        return HAL_I2C_Mem_Write(bus->handle, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT, (uint8_t*)data, length, I2CBusGetTimeout(bus)) == HAL_OK;


    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    isSuccess = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    if (isSuccess)
        isSuccess = I2CBusSoftSendByte(bus, reg);

    for (i = 0; isSuccess && i < length; i++)
        isSuccess = I2CBusSoftSendByte(bus, data[i]);

    I2CBusSoftStop(bus);
    return isSuccess;
}

uint8_t I2CBusReadArray(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)
{
    return I2CBusReadArrayTrace(bus, address, reg, buffer, length, NULL);
}

uint8_t I2CBusReadArrayTrace(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length, uint8_t* stage)
{
    uint16_t i;
    uint8_t isSuccess;

    if (stage)
        *stage = 0;
    if (!bus || address > 0x7FU || !buffer || length == 0)
        return 0;

    if (bus->handle)
        return HAL_I2C_Mem_Read(bus->handle, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT, buffer, length, I2CBusGetTimeout(bus)) == HAL_OK;


    if (!I2CBusSoftValid(bus))
        return 0;

    I2CBusSoftStart(bus);
    isSuccess = I2CBusSoftSendByte(bus, (uint8_t)(address << 1));
    if (stage)
        *stage = 1;
    if (isSuccess)
    {
        if (stage)
            *stage = 2;
        isSuccess = I2CBusSoftSendByte(bus, reg);
    }

    if (isSuccess)
    {
        if (stage)
            *stage = 3;
        I2CBusSoftStart(bus);
        isSuccess = I2CBusSoftSendByte(bus, (uint8_t)((address << 1) | 0x01U));
    }

    if (isSuccess)
    {
        if (stage)
            *stage = 4;
        for (i = 0; i < length; i++)
            buffer[i] = I2CBusSoftReceiveByte(bus, i + 1U < length);
    }

    I2CBusSoftStop(bus);
    return isSuccess;
}

uint8_t I2CBusIsReady(const I2CBus* bus)
{
    if (!bus || !bus->handle)
        return 0;

    return HAL_I2C_GetState(bus->handle) == HAL_I2C_STATE_READY && !__HAL_I2C_GET_FLAG(bus->handle, I2C_FLAG_BUSY);
}

uint8_t I2CBusReadArrayAsync(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)
{
    if (!bus || !bus->handle || address > 0x7FU || !buffer || length == 0)
        return 0;

    if (!I2CBusIsReady(bus))
        return 0;

    return HAL_I2C_Mem_Read_IT(bus->handle, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT, buffer, length) == HAL_OK;
}

uint8_t I2CBusReset(const I2CBus* bus)
{
    uint32_t primask;

    if (!bus || !bus->handle || !bus->handle->Instance)
        return 0;

    primask = CriticalEnter();
    __HAL_I2C_DISABLE_IT(bus->handle, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR);
    __HAL_I2C_DISABLE(bus->handle);
    CriticalExit(primask);

    if (HAL_I2C_DeInit(bus->handle) != HAL_OK)
        return 0;
    if (HAL_I2C_Init(bus->handle) != HAL_OK)
    {
        __HAL_I2C_DISABLE(bus->handle);
        return 0;
    }
    if (I2CBusIsReady(bus))
        return 1;

    __HAL_I2C_DISABLE(bus->handle);
    return 0;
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
    uint8_t isAcknowledged;

    for (i = 0; i < 8; i++)
    {
        I2CBusWriteSDA(bus, (value & (0x80U >> i)) != 0);
        I2CBusWriteSCL(bus, 1);
        I2CBusWriteSCL(bus, 0);
    }

    I2CBusWriteSDA(bus, 1);
    I2CBusWriteSCL(bus, 1);
    isAcknowledged = HAL_GPIO_ReadPin(bus->sdaPort, bus->sdaPin) == GPIO_PIN_RESET;
    I2CBusWriteSCL(bus, 0);

    return isAcknowledged;
}

uint8_t I2CBusSoftReceiveByte(const I2CBus* bus, uint8_t isAckEnabled)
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

    I2CBusWriteSDA(bus, isAckEnabled ? 0 : 1);
    I2CBusWriteSCL(bus, 1);
    I2CBusWriteSCL(bus, 0);
    I2CBusWriteSDA(bus, 1);

    return value;
}
