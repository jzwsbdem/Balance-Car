#pragma once
#include "stm32f4xx_hal.h"

enum
{
    serialBufferSize = 256
};

// clang-format off
typedef struct
{
    UART_HandleTypeDef* handle;
    uint8_t rxBuffer[serialBufferSize];
    uint8_t txBuffer[serialBufferSize];
    volatile uint16_t rxHead, rxTail, txHead, txTail;
    uint8_t rxByte, txByte;
    volatile uint8_t rxActive, txActive;
    volatile uint32_t rxOverflowCount, errorCount, txRejectedCount;
}
Serial;
// clang-format on

void SerialInit(Serial* device);
void SerialPoll(Serial* device);
uint8_t SerialReadByte(Serial* device, uint8_t* byte);
/* Nonblocking, all-or-nothing enqueue. Returns 0 on insufficient space. */
uint16_t SerialSendArray(Serial* device, const uint8_t* data, uint16_t length);
uint8_t SerialSendByte(Serial* device, uint8_t byte);
void SerialOnRx(Serial* device);
void SerialOnTx(Serial* device);
void SerialOnError(Serial* device);
