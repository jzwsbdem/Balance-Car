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

uint8_t MenuInit();
void MenuTask();
MenuPage MenuGetPage();
void MenuSwitchPage(MenuPage nextPage);
void MenuRequestRedraw();
