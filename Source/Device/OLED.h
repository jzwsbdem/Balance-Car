#pragma once
#include "I2CBus.h"

#define OLED_WIDTH 128U
#define OLED_PAGES 8U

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
void OLEDInvertRows(const OLED* oled, uint8_t y, uint8_t height);
void OLEDShowNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLEDShowSignedNum(const OLED* oled, uint8_t line, uint8_t column, int32_t number, uint8_t length);
void OLEDShowHexNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLEDShowBinNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length);

void OLEDReadBuffer(const OLED* oled, uint8_t buffer[OLED_PAGES][OLED_WIDTH]);
void OLEDWritePage(const OLED* oled, uint8_t page, const uint8_t data[OLED_WIDTH]);
void OLEDRequestFullRefresh(const OLED* oled);
