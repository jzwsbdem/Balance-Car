#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    I2C_HandleTypeDef* handle;
    GPIO_TypeDef* sclPort;
    uint16_t sclPin;
    GPIO_TypeDef* sdaPort;
    uint16_t sdaPin;
    uint16_t delayUs;
    uint32_t timeoutMs;
}
I2CBus;

uint8_t I2CBusInit(const I2CBus* bus);
uint8_t I2CBusProbe(const I2CBus* bus, uint8_t address);
uint8_t I2CBusWriteByte(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t data);
uint8_t I2CBusWriteArray(const I2CBus* bus, uint8_t address, uint8_t reg, const uint8_t* data, uint16_t length);
uint8_t I2CBusReadArray(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length);
uint8_t I2CBusReadArrayTrace(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length, uint8_t* stage);
uint8_t I2CBusReadArrayAsync(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length);
uint8_t I2CBusIsReady(const I2CBus* bus);
uint8_t I2CBusReset(const I2CBus* bus);

void I2CBusSoftStart(const I2CBus* bus);
void I2CBusSoftStop(const I2CBus* bus);
uint8_t I2CBusSoftSendByte(const I2CBus* bus, uint8_t value);
uint8_t I2CBusSoftReceiveByte(const I2CBus* bus, uint8_t isAckEnabled);
