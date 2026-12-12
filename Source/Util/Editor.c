#include "Editor.h"
#include <math.h>
#include <stddef.h>

static uint32_t revision;

uint32_t EditorGetRevision()
{
    return revision;
}

const ParameterInfo* EditorGet(const ParameterGroup* group, uint8_t index)
{
    return group && index < group->count ? &group->items[index] : NULL;
}

uint8_t EditorRead(const ParameterGroup* group, uint8_t index, float* value)
{
    float current;

    if (!value || !EditorGet(group, index) || !group->read(group->context, index, &current) || !isfinite(current))
        return 0;
    *value = current;
    return 1;
}

uint8_t EditorWrite(const ParameterGroup* group, uint8_t index, float value)
{
    const ParameterInfo* info = EditorGet(group, index);

    if (!info || !isfinite(value) || value < info->min || value > info->max)
        return 0;
    float before, after;
    if (!EditorRead(group, index, &before) || !group->write(group->context, index, value) ||
        !EditorRead(group, index, &after))
        return 0;
    if (after != before)
        revision++;
    return 1;
}
