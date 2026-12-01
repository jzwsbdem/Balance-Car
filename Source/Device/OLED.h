#pragma once
#include "I2CBus.h"

typedef struct
{
    const I2CBus* bus;
    uint8_t address;
}
OLED;

uint8_t OLEDInit(const OLED* oled);
void OLEDRefreshTask();
uint8_t OLEDProbe(const OLED* oled);
void OLEDClear(const OLED* oled);
uint8_t OLEDGetCenterColumn(const char* string);
void OLEDShowChar(const OLED* oled, uint8_t line, uint8_t column, char ch);
void OLEDShowCharEx(const OLED* oled, uint8_t line, uint8_t column, char ch, uint8_t isInverted);
void OLEDShowString(const OLED* oled, uint8_t line, uint8_t column, const char* string);
void OLEDShowLine(const OLED* oled, uint8_t line, uint8_t column, const char* string, uint8_t isInverted);
void OLEDShowPopup(const OLED* oled, const char* line1, const char* line2);
void OLEDInvertRows(const OLED* oled, uint8_t y, uint8_t height);
void OLEDShowNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLEDShowSignedNum(const OLED* oled, uint8_t line, uint8_t column, int32_t number, uint8_t length);
void OLEDShowHexNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLEDShowBinNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);

void OLEDSlideCaptureSource(const OLED* oled);
void OLEDSlideCaptureTarget(const OLED* oled);
void OLEDSlideCompose(const OLED* oled, uint8_t offset, uint8_t isRight);
