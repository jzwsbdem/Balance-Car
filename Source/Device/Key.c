#include "Key.h"
#include "Scheduler.h"
#include "Timer.h"

#define KEY_MAX_COUNT 8U
#define KEY_DEBOUNCE_MS 20U

static Key* keys[KEY_MAX_COUNT];

static uint8_t KeyRegisterInstance(Key* key);
static void KeyScanOne(Key* key, uint32_t now);

uint8_t KeyInit(Key* key)
{
    if (!key || !key->port || !key->pin)
        return 0;

    key->isSampledPressed = 0;
    key->isStablePressed = 0;
    key->isPressPending = 0;
    key->isReleasePending = 0;
    key->sampleChangedTick = TimerGetTick();

    if (!KeyRegisterInstance(key))
        return 0;

    return TaskRegister(10, KeyScanTask);
}

void KeyScanTask()
{
    uint8_t i;
    uint32_t now = TimerGetTick();

    for (i = 0; i < KEY_MAX_COUNT; i++)
    {
        if (keys[i])
            KeyScanOne(keys[i], now);
    }
}

uint8_t KeyIsPressed(const Key* key)
{
    return key ? key->isStablePressed : 0;
}

uint8_t KeyTakePressed(Key* key)
{
    uint8_t isPending;

    if (!key)
        return 0;

    isPending = key->isPressPending;
    key->isPressPending = 0;
    return isPending;
}

uint8_t KeyTakeReleased(Key* key)
{
    uint8_t isPending;

    if (!key)
        return 0;

    isPending = key->isReleasePending;
    key->isReleasePending = 0;
    return isPending;
}

void KeyTrigger(Key* key)
{
    if (!key)
        return;

    key->isPressPending = 1;
}

static uint8_t KeyRegisterInstance(Key* key)
{
    uint8_t i;

    for (i = 0; i < KEY_MAX_COUNT; i++)
    {
        if (keys[i] == key)
            return 1;
    }

    for (i = 0; i < KEY_MAX_COUNT; i++)
    {
        if (!keys[i])
        {
            keys[i] = key;
            return 1;
        }
    }

    return 0;
}

static void KeyScanOne(Key* key, uint32_t now)
{
    GPIO_PinState level;
    uint8_t isPressed;

    level = HAL_GPIO_ReadPin(key->port, key->pin);
    isPressed = key->isActiveHigh ? (level == GPIO_PIN_SET) : (level == GPIO_PIN_RESET);

    if (isPressed != key->isSampledPressed)
    {
        key->isSampledPressed = isPressed;
        key->sampleChangedTick = now;
        return;
    }

    if (isPressed == key->isStablePressed || now - key->sampleChangedTick < KEY_DEBOUNCE_MS)
        return;

    if (isPressed)
        key->isPressPending = 1;
    else
        key->isReleasePending = 1;

    key->isStablePressed = isPressed;
}
