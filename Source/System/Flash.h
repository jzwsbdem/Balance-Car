#pragma once
#include <stdint.h>

typedef enum
{
    flashSlotParams = 0,
    flashSlotPath,
    flashSlotCount
}
FlashSlot;

typedef enum
{
    flashEmpty = 0,
    flashReady,
    flashInvalid
}
FlashStatus;


FlashStatus FlashGetStatus(FlashSlot slot);
uint8_t FlashWrite(FlashSlot slot, uint16_t version, const void* data, uint32_t length);
uint8_t FlashRead(FlashSlot slot, uint16_t version, void* data, uint32_t maxLength, uint32_t* outLength);

uint8_t FlashErase(FlashSlot slot);
uint8_t FlashValid(FlashSlot slot, uint16_t version);
