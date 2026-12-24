#pragma once
#include "stm32f4xx_hal.h"

#define SERIAL_BUFFER_SIZE 512U

typedef struct
{
    UART_HandleTypeDef* handle;
    uint8_t rxBuffer[SERIAL_BUFFER_SIZE];
    uint32_t rxTicks[SERIAL_BUFFER_SIZE];
    uint8_t txBuffer[SERIAL_BUFFER_SIZE];
    volatile uint16_t rxHead, rxTail, txHead, txTail, txChunkLength;
    uint8_t rxByte;
    volatile uint8_t isRxActive, isTxActive;
    volatile uint32_t rxOverflowCount, errorCount, txRejectedCount;
}
Serial;

void SerialInit(Serial* device);
void SerialPoll(Serial* device);
uint8_t SerialReadByte(Serial* device, uint8_t* byte);
uint8_t SerialReadTimedByte(Serial* device, uint8_t* byte, uint32_t* tick);
void SerialDiscardRx(Serial* device);


uint16_t SerialSendArray(Serial* device, const uint8_t* data, uint16_t length);
uint8_t SerialSendByte(Serial* device, uint8_t byte);
void SerialOnRx(Serial* device);
void SerialOnTx(Serial* device);
void SerialOnError(Serial* device);
