#pragma once
#include <stdint.h>

typedef struct
{
    uint8_t isVisible;
    uint32_t lastTick;
}
MenuBlink;

typedef struct
{
    int16_t start;
    int16_t current;
    int16_t target;
    uint32_t startTick;
    uint32_t slideTime;
    uint8_t isActive;
}
MenuSlide;

void MenuBlinkReset(MenuBlink* blink, uint32_t now);
uint8_t MenuBlinkUpdate(MenuBlink* blink, uint32_t now, uint32_t blinkTime);
void MenuSlideStart(MenuSlide* slide, int16_t start, int16_t target, uint32_t now, uint32_t slideTime);
uint8_t MenuSlideUpdate(MenuSlide* slide, uint32_t now);
