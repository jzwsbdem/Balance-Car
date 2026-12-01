#include "Key.h"
#include "Scheduler.h"
#include "Timer.h"

enum
{
    keyMaxCount = 8,
    keyDebounceMs = 20
};

static Key* keys[keyMaxCount];

uint8_t KeyInit(Key* key)
{
    if (!key || !key->port || !key->pin)
        return 0;

    key->sampledPressed = 0;
    key->stablePressed = 0;
    key->pressedEvent = 0;
    key->releasedEvent = 0;
    key->sampleChangedAt = GetTimerTick();

    if (!KeyRegisterInstance(key))
        return 0;

    return TaskRegister(10, KeyScanTask);
}

void KeyScanTask()
{
    uint8_t i;
    uint32_t now = GetTimerTick();

    for (i = 0; i < keyMaxCount; i++)
    {
        if (keys[i])
            KeyScanOne(keys[i], now);
    }
}

uint8_t KeyIsPressed(const Key* key)
{
    return key ? key->stablePressed : 0;
}

uint8_t KeyIsPressedEvent(Key* key)
{
    uint8_t event;

    if (!key)
        return 0;

    event = key->pressedEvent;
    key->pressedEvent = 0;
    return event;
}

uint8_t KeyIsReleased(Key* key)
{
    uint8_t event;

    if (!key)
        return 0;

    event = key->releasedEvent;
    key->releasedEvent = 0;
    return event;
}

uint8_t KeyRegisterInstance(Key* key)
{
    uint8_t i;

    for (i = 0; i < keyMaxCount; i++)
    {
        if (keys[i] == key)
            return 1;
    }

    for (i = 0; i < keyMaxCount; i++)
    {
        if (!keys[i])
        {
            keys[i] = key;
            return 1;
        }
    }

    return 0;
}

void KeyScanOne(Key* key, uint32_t now)
{
    GPIO_PinState level;
    uint8_t pressed;

    if (!key || !key->port || !key->pin)
        return;

    level = HAL_GPIO_ReadPin(key->port, key->pin);
    pressed = key->activeHigh ? (level == GPIO_PIN_SET) : (level == GPIO_PIN_RESET);

    if (pressed != key->sampledPressed)
    {
        key->sampledPressed = pressed;
        key->sampleChangedAt = now;
    }
    else if (pressed != key->stablePressed && now - key->sampleChangedAt >= keyDebounceMs)
    {
        if (!key->stablePressed && pressed)
            key->pressedEvent = 1;
        else if (key->stablePressed && !pressed)
            key->releasedEvent = 1;

        key->stablePressed = pressed;
    }
}
