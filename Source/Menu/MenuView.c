#include "MenuView.h"
#include "MenuAnim.h"
#include "Timer.h"
#include <stdio.h>
#include <math.h>

#define MENU_SLIDE_FIRST_PAGE 2U
#define MENU_SLIDE_END_PAGE 7U

typedef struct
{
    MenuSlide slide;
    uint8_t isDrawn;
    uint8_t isSettled;
}
MenuListState;

static const OLED* viewOLED;
static MenuDisplay displayState;
static MenuListState listState;
static MenuBlink mainTick;
static MenuBlink subtitleBlink;
static const char* lastSubtitle;
static uint8_t slideSource[OLED_PAGES][OLED_WIDTH];
static uint8_t slideTarget[OLED_PAGES][OLED_WIDTH];

static void MenuDisplaySetLine(uint8_t line, const char* text, uint8_t width)
{
    char* value = displayState.lines[line - 1U];
    uint8_t i = 0;

    while (text && i < width && text[i])
    {
        uint8_t ch = (uint8_t)text[i];
        value[i] = ch >= 32U && ch <= 126U ? (char)ch : '?';
        i++;
    }
    value[i] = '\0';
}

static void MenuBlinksReset()
{
    uint32_t now = TimerGetTick();
    MenuBlinkReset(&mainTick, now);
    MenuBlinkReset(&subtitleBlink, now);
}

void MenuViewInit(const OLED* display)
{
    viewOLED = display;
    displayState = (MenuDisplay){ .selected = MENU_DISPLAY_NO_SELECTION };
    listState = (MenuListState){0};
    MenuViewResume();
}

const MenuDisplay* MenuViewGetDisplay()
{
    return &displayState;
}

void MenuViewResume()
{
    MenuBlinksReset();
    lastSubtitle = 0;
}

void MenuViewCaptureSource()
{
    OLEDReadBuffer(viewOLED, slideSource);
}

void MenuViewCaptureTarget()
{
    OLEDReadBuffer(viewOLED, slideTarget);
}

void MenuViewSlide(int16_t offset)
{
    uint8_t pageBuffer[OLED_WIDTH];
    uint8_t isRight = offset < 0;
    uint16_t absOffset = (uint16_t)(isRight ? -offset : offset);
    uint8_t page;
    uint16_t x;

    if (absOffset > OLED_WIDTH)
        absOffset = OLED_WIDTH;

    for (page = MENU_SLIDE_FIRST_PAGE; page < MENU_SLIDE_END_PAGE; page++)
    {
        for (x = 0; x < OLED_WIDTH; x++)
        {
            if (isRight)
                pageBuffer[x] = x < absOffset ? slideTarget[page][OLED_WIDTH - absOffset + x] : slideSource[page][x - absOffset];
            else
                pageBuffer[x] = x < OLED_WIDTH - absOffset ? slideSource[page][x + absOffset] : slideTarget[page][x - (OLED_WIDTH - absOffset)];
        }
        OLEDWritePage(viewOLED, page, pageBuffer);
    }
}

void MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t isFullRedraw)
{
    uint8_t column;

    MenuDisplaySetLine(1, title, MENU_DISPLAY_COLUMNS);
    if (!title)
        return;

    column = OLEDGetCenterColumn(title);

    if (isFullRedraw)
    {
        OLEDShowString(viewOLED, 1, column, title);
        return;
    }

    if (blinkTime == 0)
        return;

    OLEDShowLine(viewOLED, 1, mainTick.isVisible ? column : 1, mainTick.isVisible ? title : "", 0);
}

void MenuShowSubtitle(const char* text, uint32_t blinkTime)
{
    MenuDisplaySetLine(2, text, MENU_DISPLAY_COLUMNS);
    if (text != lastSubtitle)
    {
        MenuBlinkReset(&subtitleBlink, TimerGetTick());
        lastSubtitle = text;
    }
    if (!text || !MenuBlinkUpdate(&subtitleBlink, TimerGetTick(), blinkTime))
    {
        OLEDShowLine(viewOLED, 2, 1, "", 0);
        return;
    }

    OLEDShowLine(viewOLED, 2, OLEDGetCenterColumn(text), text, 0);
}

void MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime)
{
    uint8_t isVisible = !blinkTime || mainTick.isVisible;
    OLEDShowCharEx(viewOLED, line, column, isVisible ? '>' : ' ', 1);
}

void MenuShowList(const char* const* items, uint8_t count, uint8_t index, uint8_t isFullRedraw)
{
    MenuListState* anim = &listState;
    uint32_t now = TimerGetTick();
    uint8_t i;
    int16_t targetY;
    uint8_t isMoved = 0;

    if (!items || count > 5U || index >= count)
        return;

    displayState.kind = menuDisplayList;
    displayState.selected = index;
    for (i = 0; i < 5U; i++)
        MenuDisplaySetLine(3U + i, i < count ? items[i] : NULL, MENU_DISPLAY_COLUMNS - 3U);
    targetY = (int16_t)((2U + index) * 8U);

    if (isFullRedraw)
    {
        OLEDClear(viewOLED);
        MenuSlideStart(&anim->slide, targetY, targetY, now, 0);
        anim->isDrawn = 0;
        anim->isSettled = 0;
    }
    else
    {
        isMoved = MenuSlideUpdate(&anim->slide, now);
        if (anim->slide.target != targetY)
        {
            MenuSlideStart(&anim->slide, anim->slide.current, targetY, now, 100);
            anim->isDrawn = 0;
            anim->isSettled = 0;
        }
    }

    if (isMoved || !anim->isDrawn)
    {
        for (i = 0; i < count; i++)
            OLEDShowLine(viewOLED, (uint8_t)(3U + i), 4, items[i], 0);
        OLEDInvertRows(viewOLED, (uint8_t)anim->slide.current, 8U);
        anim->isDrawn = 1;
    }

    if (isMoved)
        anim->isSettled = 0;
    if (!anim->slide.isActive && !anim->isSettled)
    {
        MenuBlinkReset(&mainTick, now);
        anim->isSettled = 1;
    }
    MenuBlinkUpdate(&mainTick, now, 500);
    if (!anim->slide.isActive)
        MenuShowSign((uint8_t)(3U + index), 2, 500);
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

    MenuDisplaySetLine(8, line, MENU_DISPLAY_COLUMNS);
    OLEDShowLine(viewOLED, 8, OLEDGetCenterColumn(line), line, 0);
}

void MenuShowPopup(const char* line1, const char* line2)
{
    uint8_t pageBuffer[OLED_WIDTH];
    uint8_t page;
    uint8_t x;
    uint8_t border;

    displayState.kind = menuDisplayPopup;
    displayState.selected = MENU_DISPLAY_NO_SELECTION;
    for (page = 2; page <= 6; page++)
    {
        MenuDisplaySetLine(page + 1U, NULL, MENU_DISPLAY_COLUMNS);
        border = 0x00U;
        if (page == 2)
            border = 0x01U;
        else if (page == 6)
            border = 0x80U;
        for (x = 0; x < OLED_WIDTH; x++)
        {
            pageBuffer[x] = x > 4 && x < 123 ? border : 0x00U;
            if (x == 4 || x == 123)
                pageBuffer[x] = 0xFFU;
        }

        OLEDWritePage(viewOLED, page, pageBuffer);
    }

    MenuDisplaySetLine(4, line1, MENU_DISPLAY_COLUMNS);
    MenuDisplaySetLine(6, line2, MENU_DISPLAY_COLUMNS);
    if (line1)
        OLEDShowString(viewOLED, 4, OLEDGetCenterColumn(line1), line1);
    if (line2)
        OLEDShowString(viewOLED, 6, OLEDGetCenterColumn(line2), line2);
}

void MenuFormatValue(char* text, const char* label, float value, uint8_t isValid)
{
    long scaled;
    long magnitude;

    if (!isValid || !isfinite(value) || fabsf(value) > 99999.0f)
    {
        snprintf(text, 22, "%s: --", label);
        return;
    }
    scaled = lroundf(value * 1000.0f);
    magnitude = scaled < 0 ? -scaled : scaled;
    snprintf(text, 22, "%s:%s%ld.%03ld", label, scaled < 0 ? "-" : "", magnitude / 1000, magnitude % 1000);
}

void MenuShowStatus(const MenuStatusData* data, uint8_t isFullRedraw)
{
    uint8_t i;

    displayState.kind = menuDisplayStatus;
    displayState.selected = MENU_DISPLAY_NO_SELECTION;
    if (isFullRedraw)
        OLEDClear(viewOLED);
    MenuShowTitle(data->title, 0, isFullRedraw);
    for (i = 0; i < 6; i++)
    {
        MenuDisplaySetLine(i + 2U, data->lines[i], MENU_DISPLAY_COLUMNS);
        OLEDShowLine(viewOLED, i + 2U, 1, data->lines[i], 0);
    }
    MenuShowButtonConfig(data->buttons[0], data->buttons[1], data->buttons[2], data->buttons[3]);
}
