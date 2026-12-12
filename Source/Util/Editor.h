#pragma once
#include <stdint.h>

typedef struct
{
    const char* name;
    float step;
    float min;
    float max;
    const char* unit;
}
ParameterInfo;

typedef struct
{
    const ParameterInfo* items;
    uint8_t count;
    uint8_t context;
    uint8_t (*read)(uint8_t context, uint8_t index, float* value);
    uint8_t (*write)(uint8_t context, uint8_t index, float value);
}
ParameterGroup;

const ParameterInfo* EditorGet(const ParameterGroup* group, uint8_t index);
uint8_t EditorRead(const ParameterGroup* group, uint8_t index, float* value);
uint32_t EditorGetRevision();
uint8_t EditorWrite(const ParameterGroup* group, uint8_t index, float value);
