#include "MenuView.h"
#include "MenuAnim.h"
#include "Board.h"
#include "OLED.h"
#include "Timer.h"

typedef struct
{
    MenuSlide slide;
    uint8_t drawn;
    uint8_t settled;
}
MenuListState;

static MenuListState listState;
static MenuBlink mainTick;
static MenuBlink subtitleBlink;
static const char* lastSubtitle;

static void MenuBlinksReset()
{
    uint32_t now = GetTimerTick();
    MenuBlinkReset(&mainTick, now);
    MenuBlinkReset(&subtitleBlink, now);
}

void MenuViewInit()
{
    listState = (MenuListState){0};
    MenuViewResume();
}

void MenuViewResume()
{
    MenuBlinksReset();
    lastSubtitle = 0;
}

void MenuViewCaptureSource()
{
    OLEDSlideCaptureSource(&oled);
}

void MenuViewCaptureTarget()
{
    OLEDSlideCaptureTarget(&oled);
}

void MenuViewSlide(int16_t offset)
{
    OLEDSlideCompose(&oled, (uint8_t)(offset < 0 ? -offset : offset), offset < 0);
}

void MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t fullRedraw)
{
    uint8_t column;

    if (!title)
        return;

    column = OLEDGetCenterColumn(title);

    if (fullRedraw)
    {
        OLEDShowString(&oled, 1, column, title);
        return;
    }

    if (blinkTime == 0)
        return;

    if (mainTick.visible)
        OLEDShowLine(&oled, 1, column, title, 0);
    else
        OLEDShowLine(&oled, 1, 1, "", 0);
}

void MenuShowSubtitle(const char* text, uint32_t blinkTime)
{
    if (text != lastSubtitle)
    {
        MenuBlinkReset(&subtitleBlink, GetTimerTick());
        lastSubtitle = text;
    }
    if (!text || !MenuBlinkUpdate(&subtitleBlink, GetTimerTick(), blinkTime))
    {
        OLEDShowLine(&oled, 2, 1, "", 0);
        return;
    }

    OLEDShowLine(&oled, 2, OLEDGetCenterColumn(text), text, 0);
}

void MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime)
{
    uint8_t visible = !blinkTime || mainTick.visible;
    OLEDShowCharEx(&oled, line, column, visible ? '>' : ' ', 1);
}

void MenuShowList(const char* const* items, uint8_t count, uint8_t index, uint8_t fullRedraw)
{
    MenuListState* anim = &listState;
    uint32_t now = GetTimerTick();
    uint8_t i;
    int16_t targetY;
    uint8_t moved = 0;

    if (!items || count > 5U || index >= count)
        return;

    targetY = (int16_t)((2U + index) * 8U);

    if (fullRedraw)
    {
        /* Lists are drawn before titles; clear once before drawing the page. */
        OLEDClear(&oled);
        MenuSlideStart(&anim->slide, targetY, targetY, now, 0);
        anim->drawn = 0;
        anim->settled = 0;
    }
    else
    {
        moved = MenuSlideUpdate(&anim->slide, now);
        if (anim->slide.target != targetY)
        {
            MenuSlideStart(&anim->slide, anim->slide.current, targetY, now, 100);
            anim->drawn = 0;
            anim->settled = 0;
        }
    }

    if (moved || !anim->drawn)
    {
        for (i = 0; i < count; i++)
            OLEDShowLine(&oled, (uint8_t)(3U + i), 4, items[i], 0);
        OLEDInvertRows(&oled, (uint8_t)anim->slide.current, 8U);
        anim->drawn = 1;
    }

    if (moved)
        anim->settled = 0;
    if (!anim->slide.active && !anim->settled)
    {
        MenuBlinkReset(&mainTick, now);
        anim->settled = 1;
    }
    MenuBlinkUpdate(&mainTick, now, 500);
    if (!anim->slide.active)
    {
        MenuShowSign((uint8_t)(3U + index), 2, 500);
    }
}

void MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4)
{
    const char* labels[4] = { label1, label2, label3, label4 };
    const char* text;
    char line[20];
    uint8_t i;
    uint8_t pos = 0;

    for (i = 0; i < 4; i++)
    {
        text = (labels[i] && labels[i][0] && labels[i][1]) ? labels[i] : "--";

        line[pos++] = (char)('1' + i);
        line[pos++] = ':';
        line[pos++] = text[0];
        line[pos++] = text[1];
        if (i < 3)
            line[pos++] = ' ';
    }
    line[pos] = '\0';

    OLEDShowLine(&oled, 8, OLEDGetCenterColumn(line), line, 0);
}

void MenuShowPopup(const char* line1, const char* line2)
{
    OLEDShowPopup(&oled, line1, line2);
}
