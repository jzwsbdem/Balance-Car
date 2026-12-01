#include "MenuAnim.h"

void MenuBlinkReset(MenuBlink* blink, uint32_t now)
{
    if (!blink)
        return;
    blink->isVisible = 1;
    blink->lastTick = now;
}

uint8_t MenuBlinkUpdate(MenuBlink* blink, uint32_t now, uint32_t blinkTime)
{
    uint32_t steps;
    if (!blink)
        return 1;
    if (!blinkTime)
    {
        MenuBlinkReset(blink, now);
        return 1;
    }
    steps = (now - blink->lastTick) / blinkTime;
    if (steps)
    {
        blink->lastTick += steps * blinkTime;
        blink->isVisible ^= (uint8_t)(steps & 1U);
    }
    return blink->isVisible;
}

void MenuSlideStart(MenuSlide* slide, int16_t start, int16_t target, uint32_t now, uint32_t slideTime)
{
    if (!slide)
        return;

    slide->start = start;
    slide->current = slideTime ? start : target;
    slide->target = target;
    slide->startTick = now;
    slide->slideTime = slideTime;
    slide->isActive = slideTime && start != target;
}

uint8_t MenuSlideUpdate(MenuSlide* slide, uint32_t now)
{
    uint32_t elapsed, progress, eased;
    int16_t previous;
    int32_t distance;

    if (!slide || !slide->isActive)
        return 0;

    previous = slide->current;
    elapsed = now - slide->startTick;
    if (elapsed >= slide->slideTime)
    {
        slide->current = slide->target;
        slide->isActive = 0;
    }
    else
    {
        progress = (uint32_t)((uint64_t)elapsed * 1024U / slide->slideTime);
        eased = 2048U * progress - progress * progress;
        distance = (int32_t)slide->target - slide->start;
        slide->current = (int16_t)(slide->start + (int64_t)distance * eased / 1048576);
    }
    return slide->current != previous;
}
