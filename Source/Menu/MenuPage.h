#pragma once
#include "MenuCore.h"

void MenuPageInit();
void MenuPageOnEnter(MenuPage page);
MenuPage MenuPageProcess(MenuPage page, MenuKey key, uint8_t isFullRedraw);
