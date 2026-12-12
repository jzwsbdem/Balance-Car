#pragma once
#include "OLED.h"
#include <stdint.h>

typedef struct
{
    const char* title;
    const char* lines[6];
    const char* buttons[4];
}
MenuStatusData;

void MenuViewInit(const OLED* display);
void MenuViewResume();
void MenuViewCaptureSource();
void MenuViewCaptureTarget();
void MenuViewSlide(int16_t offset);
void MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t isFullRedraw);
void MenuShowSubtitle(const char* text, uint32_t blinkTime);
void MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime);
void MenuShowList(const char* const* items, uint8_t count, uint8_t index, uint8_t isFullRedraw);
void MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4);
void MenuShowPopup(const char* line1, const char* line2);

void MenuFormatValue(char* text, const char* label, float value, uint8_t isValid);
void MenuShowStatus(const MenuStatusData* data, uint8_t isFullRedraw);
