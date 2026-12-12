#pragma once
#include "MenuCore.h"
#include "MenuView.h"

typedef struct
{
    const char* text;
    MenuPage target;
    void (*action)();
}
MenuItem;

typedef struct
{
    const char* name;
    float step;
    float min;
    float max;
    const char* unit;
}
MenuParameter;

typedef struct
{
    const char* title;
    uint32_t titleBlinkMs;
    const char* (*subtitle)(uint8_t index);

    const MenuItem* items;
    const MenuParameter* (*readParameter)(uint8_t context, uint8_t index);
    uint8_t count;

    uint8_t context;
    uint8_t (*readValue)(uint8_t context, uint8_t index, float* value);
    uint8_t (*writeValue)(uint8_t context, uint8_t index, float value);

    void (*readStatus)(MenuStatusData* data);
    void (*onEnter)(MenuPage previousPage);
    void (*onUpdate)();
    uint8_t (*canLeave)(MenuPage nextPage);
    void (*onBack)();
}
MenuPageConfig;

const MenuPageConfig* MenuConfigGet(MenuPage page);
