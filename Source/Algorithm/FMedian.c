#include "FMedian.h"
#include <math.h>

uint8_t FMedianInit(FMedian* filter, float initialValue)
{
    if (!filter || !isfinite(initialValue))
        return 0;

    *filter = (FMedian)
    {
        .samples = { initialValue, initialValue, initialValue },
        .value = initialValue,
        .isInitialized = 1
    };
    return 1;
}

uint8_t FMedianReset(FMedian* filter, float initialValue)
{
    if (!filter || !filter->isInitialized)
        return 0;

    return FMedianInit(filter, initialValue);
}

uint8_t FMedianUpdate(FMedian* filter, float input)
{
    float a;
    float b;
    float c;
    float temporary;

    if (!filter || !filter->isInitialized || !isfinite(input))
        return 0;

    a = input;
    b = filter->samples[(filter->index + 1U) % 3U];
    c = filter->samples[(filter->index + 2U) % 3U];
    if (a > b)
    {
        temporary = a;
        a = b;
        b = temporary;
    }
    if (b > c)
    {
        temporary = b;
        b = c;
        c = temporary;
    }
    if (a > b)
    {
        temporary = a;
        a = b;
        b = temporary;
    }

    filter->samples[filter->index] = input;
    filter->index = (filter->index + 1U) % 3U;
    filter->value = b;
    return 1;
}
