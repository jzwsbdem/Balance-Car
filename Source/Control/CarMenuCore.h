#pragma once
#include <stdint.h>

typedef enum
{
    menuPageSelection = 0,
    menuPageMode1,
    menuPageMode2,
    menuPageMode3,
    menuPageMode4,
    menuPageMode5,
    menuPageCount
}
MenuPage;

typedef enum
{
    menuKeyNone = 0,
    menuKeyConfirm,
    menuKeyBack,
    menuKeyUp,
    menuKeyDown
}
MenuKey;

typedef struct
{
    uint8_t visible;
    uint32_t lastTick;
}
MenuBlink;

typedef struct
{
    int16_t curY;
    uint8_t drawn;
}
MenuListAnim;

typedef void (*MenuPageHandler)(MenuKey key, uint8_t fullRedraw);

uint8_t MenuInit();
void MenuTask();
MenuPage MenuGetPage();
void MenuSwitchPage(MenuPage nextPage);
void MenuRequestRedraw();
MenuKey MenuGetPressedKey();
uint8_t MenuIndexPrev(uint8_t index, uint8_t count);
uint8_t MenuIndexNext(uint8_t index, uint8_t count);
uint8_t MenuBlinkUpdate(MenuBlink* blink, uint32_t blinkTime);
uint8_t MenuAnimUpdate(int16_t* cur, int16_t target);
void MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t fullRedraw);
void MenuShowSubtitle(const char* text, uint32_t blinkTime);
void MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime);
void MenuShowList(const char* const* items, uint8_t count, uint8_t index, MenuListAnim* anim, uint8_t fullRedraw);
void MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4);
