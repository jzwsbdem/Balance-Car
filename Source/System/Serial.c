#include "Serial.h"
#include "Critical.h"
#include "Timer.h"
#include <string.h>

static void SerialKickTx(Serial* device)
{
    uint16_t head;
    uint16_t tail;
    uint16_t chunk;

    if (device->isTxActive)
        return;

    head = device->txHead;
    tail = device->txTail;
    if (head == tail)
        return;

    chunk = head > tail ? (uint16_t)(head - tail) : (uint16_t)(SERIAL_BUFFER_SIZE - tail);
    device->txChunkLength = chunk;
    device->isTxActive = 1;

    if (HAL_UART_Transmit_IT(device->handle, &device->txBuffer[tail], chunk) != HAL_OK)
    {
        device->txChunkLength = 0;
        device->isTxActive = 0;
    }
}

void SerialInit(Serial* device)
{
    UART_HandleTypeDef* handle;

    if (!device || !device->handle)
        return;

    handle = device->handle;
    memset(device, 0, sizeof(*device));
    device->handle = handle;

    SerialPoll(device);
}

void SerialPoll(Serial* device)
{
    uint32_t primask;

    if (!device || !device->handle)
        return;

    primask = CriticalEnter();
    if (!device->isRxActive)
        device->isRxActive = HAL_UART_Receive_IT(device->handle, &device->rxByte, 1) == HAL_OK;
    SerialKickTx(device);
    CriticalExit(primask);
}

uint8_t SerialReadByte(Serial* device, uint8_t* byte)
{
    uint32_t tick;

    return SerialReadTimedByte(device, byte, &tick);
}

uint8_t SerialReadTimedByte(Serial* device, uint8_t* byte, uint32_t* tick)
{
    uint32_t primask;

    if (!device || !byte || !tick)
        return 0;

    primask = CriticalEnter();
    if (device->rxHead == device->rxTail)
    {
        CriticalExit(primask);
        return 0;
    }

    *byte = device->rxBuffer[device->rxTail];
    *tick = device->rxTicks[device->rxTail];
    device->rxTail = (device->rxTail + 1U) % SERIAL_BUFFER_SIZE;
    CriticalExit(primask);

    return 1;
}

void SerialDiscardRx(Serial* device)
{
    uint32_t primask = CriticalEnter();
    device->rxTail = device->rxHead;
    CriticalExit(primask);
}

uint16_t SerialSendArray(Serial* device, const uint8_t* data, uint16_t length)
{
    uint32_t primask;
    uint16_t head, freeBytes, first;

    if (!device || !device->handle || !data || !length)
        return 0;


    head = device->txHead;
    freeBytes = (device->txTail + SERIAL_BUFFER_SIZE - head - 1U) % SERIAL_BUFFER_SIZE;
    if (length > freeBytes)
    {
        device->txRejectedCount++;
        return 0;
    }

    first = SERIAL_BUFFER_SIZE - head;
    if (first > length)
        first = length;
    memcpy(&device->txBuffer[head], data, first);
    if (first < length)
        memcpy(device->txBuffer, data + first, length - first);

    primask = CriticalEnter();
    device->txHead = (head + length) % SERIAL_BUFFER_SIZE;
    SerialKickTx(device);
    CriticalExit(primask);

    return length;
}

uint8_t SerialSendByte(Serial* device, uint8_t byte)
{
    return SerialSendArray(device, &byte, 1) == 1;
}

void SerialOnRx(Serial* device)
{
    uint16_t next = (device->rxHead + 1U) % SERIAL_BUFFER_SIZE;

    device->isRxActive = 0;

    if (next == device->rxTail)
        device->rxOverflowCount++;
    else
    {
        device->rxBuffer[device->rxHead] = device->rxByte;
        device->rxTicks[device->rxHead] = TimerGetTick();
        device->rxHead = next;
    }

    SerialPoll(device);
}

void SerialOnTx(Serial* device)
{
    device->txTail = (uint16_t)((device->txTail + device->txChunkLength) % SERIAL_BUFFER_SIZE);
    device->txChunkLength = 0;
    device->isTxActive = 0;

    SerialKickTx(device);
}

void SerialOnError(Serial* device)
{
    device->errorCount++;

    device->isRxActive = device->handle->RxState == HAL_UART_STATE_BUSY_RX;

    SerialPoll(device);
}
