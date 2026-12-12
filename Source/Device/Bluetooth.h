#pragma once
#include "Serial.h"
#include <stdint.h>

#define BLUETOOTH_LINE_SIZE 24U

typedef struct
{
    float throttle;
    float turn;
    uint8_t isHorn;
    uint32_t tick;
    uint8_t isValid;
}
BluetoothCommand;

typedef struct
{
    Serial* serial;
    BluetoothCommand command;
    char lineBuffer[BLUETOOTH_LINE_SIZE];
    uint8_t lineLength;
    uint32_t lineTick;
    uint8_t isCapturing;
    uint8_t isInitialized;
}
Bluetooth;

uint8_t BluetoothInit(Bluetooth* bt);
void BluetoothReset(Bluetooth* bt);
void BluetoothFeedByte(Bluetooth* bt, uint8_t byte);
void BluetoothFeedTimedByte(Bluetooth* bt, uint8_t byte, uint32_t tick);
uint8_t BluetoothTakeCommand(Bluetooth* bt, BluetoothCommand* out);
