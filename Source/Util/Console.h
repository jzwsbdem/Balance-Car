#pragma once
#include "Serial.h"
#include "OLED.h"
#include <stdint.h>

uint8_t ConsoleInit(Serial* serial, const OLED* display);
void ConsoleTask();
void ConsoleRequestSync();
