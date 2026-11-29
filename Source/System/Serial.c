#include "Serial.h"
#include "Critical.h"

static void SerialKickTx(Serial* device)
{
    if (device->txActive || device->txHead == device->txTail)
        return;

    device->txByte = device->txBuffer[device->txTail];
    device->txActive = 1;

    if (HAL_UART_Transmit_IT(device->handle, &device->txByte, 1) != HAL_OK)
        device->txActive = 0;
}

void SerialInit(Serial* device)
{
    UART_HandleTypeDef* handle;

    if (!device || !device->handle)
        return;

    handle = device->handle;
    *device = (Serial){0};
    device->handle = handle;

    SerialPoll(device);
}

void SerialPoll(Serial* device)
{
    uint32_t primask;

    if (!device || !device->handle)
        return;

    primask = CriticalEnter();
    if (!device->rxActive)
        device->rxActive = HAL_UART_Receive_IT(device->handle, &device->rxByte, 1) == HAL_OK;
    SerialKickTx(device);
    CriticalExit(primask);
}

uint8_t SerialReadByte(Serial* device, uint8_t* byte)
{
    uint32_t primask;

    if (!device || !byte)
        return 0;

    primask = CriticalEnter();
    if (device->rxHead == device->rxTail)
    {
        CriticalExit(primask);
        return 0;
    }

    *byte = device->rxBuffer[device->rxTail];
    device->rxTail = (device->rxTail + 1U) % serialBufferSize;
    CriticalExit(primask);

    return 1;
}

uint16_t SerialSendArray(Serial* device, const uint8_t* data, uint16_t length)
{
    uint32_t primask;
    uint16_t free, index;

    if (!device || !device->handle || !data || !length)
        return 0;

    primask = CriticalEnter();
    free = (device->txTail + serialBufferSize - device->txHead - 1U) % serialBufferSize;

    if (length > free)
    {
        device->txRejectedCount++;
        CriticalExit(primask);
        return 0;
    }

    for (index = 0; index < length; index++)
    {
        device->txBuffer[device->txHead] = data[index];
        device->txHead = (device->txHead + 1U) % serialBufferSize;
    }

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
    uint16_t next = (device->rxHead + 1U) % serialBufferSize;

    device->rxActive = 0;

    if (next == device->rxTail)
        device->rxOverflowCount++;
    else
    {
        device->rxBuffer[device->rxHead] = device->rxByte;
        device->rxHead = next;
    }

    SerialPoll(device);
}

void SerialOnTx(Serial* device)
{
    device->txTail = (device->txTail + 1U) % serialBufferSize;
    device->txActive = 0;

    SerialKickTx(device);
}

void SerialOnError(Serial* device)
{
    device->errorCount++;

    /* HAL may retain an active RX after a nonblocking parity/noise error. */
    device->rxActive = device->handle->RxState == HAL_UART_STATE_BUSY_RX;

    SerialPoll(device);
}
