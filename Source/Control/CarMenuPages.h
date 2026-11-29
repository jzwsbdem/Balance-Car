#pragma once
#include "CarMenuCore.h"

typedef enum
{
    menuMode4Idle = 0,
    menuMode4Recording,
    menuMode4Replaying,
    menuMode4Reset
}
MenuMode4State;

void MenuPagesInit();
void MenuPagesOnEnter(MenuPage page);
void MenuSelectionPage(MenuKey key, uint8_t fullRedraw);
void MenuMode1Page(MenuKey key, uint8_t fullRedraw);
void MenuMode2Page(MenuKey key, uint8_t fullRedraw);
void MenuMode3Page(MenuKey key, uint8_t fullRedraw);
void MenuMode4Confirm(uint32_t now);
void MenuMode4Page(MenuKey key, uint8_t fullRedraw);
void MenuMode5Page(MenuKey key, uint8_t fullRedraw);
