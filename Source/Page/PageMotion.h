#pragma once
#include "MenuCore.h"

void PageMotionPrepare(MenuPage previousPage);
uint8_t PageMotionStart();
void PageMotionStop();
void PageMotionCalibrate();
void PageMotionUpdateCalibration();
uint8_t PageMotionCanLeave(MenuPage next, MenuPage status, MenuPage settings);
