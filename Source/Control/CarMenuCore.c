#include "CarMenuCore.h"
#include "CarMenuPages.h"
#include "Board.h"
#include "Key.h"
#include "OLED.h"
#include "Scheduler.h"
#include "Timer.h"

static const MenuPageHandler pageHandlers[menuPageCount] =
{
    MenuSelectionPage,
    MenuMode1Page,
    MenuMode2Page,
    MenuMode3Page,
    MenuMode4Page,
    MenuMode5Page
};

static Key* const menuKeys[4] = { &key3, &key4, &key2, &key1 };

static MenuPage currentPage;
static uint8_t pageChanged;
static MenuBlink mainBlink;
static MenuBlink subtitleBlink;

uint8_t MenuInit()
{
    uint32_t now = GetTimerTick();

    currentPage = menuPageSelection;
    mainBlink.visible = 1;
    mainBlink.lastTick = now;
    subtitleBlink.visible = 1;
    subtitleBlink.lastTick = now;
    pageChanged = 1;

    MenuPagesInit();
    return TaskRegister(20, MenuTask);
}

void MenuTask()
{
    MenuKey key = MenuGetPressedKey();
    uint8_t fullRedraw = pageChanged;

    pageChanged = 0;

    if (currentPage < menuPageCount && pageHandlers[currentPage])
        pageHandlers[currentPage](key, fullRedraw);
}

MenuPage MenuGetPage()
{
    return currentPage;
}

void MenuSwitchPage(MenuPage nextPage)
{
    if (nextPage >= menuPageCount || nextPage == currentPage)
        return;

    currentPage = nextPage;
    MenuPagesOnEnter(nextPage);
    pageChanged = 1;
}

void MenuRequestRedraw()
{
    pageChanged = 1;
}

MenuKey MenuGetPressedKey()
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        if (KeyIsPressedEvent(menuKeys[i]))
            return (MenuKey)(menuKeyConfirm + i);
    }

    return menuKeyNone;
}

uint8_t MenuIndexPrev(uint8_t index, uint8_t count)
{
    if (count == 0)
        return 0;

    return (index == 0) ? (uint8_t)(count - 1U) : (uint8_t)(index - 1U);
}

uint8_t MenuIndexNext(uint8_t index, uint8_t count)
{
    if (count == 0)
        return 0;

    return (uint8_t)((index + 1U) % count);
}

uint8_t MenuBlinkUpdate(MenuBlink* blink, uint32_t blinkTime)
{
    uint32_t now = GetTimerTick();

    if (!blink)
        return 1;

    if (blinkTime == 0)
    {
        blink->visible = 1;
        blink->lastTick = now;
        return 1;
    }

    if (now - blink->lastTick >= blinkTime)
    {
        blink->lastTick = now;
        blink->visible = !blink->visible;
    }

    return blink->visible;
}

uint8_t MenuAnimUpdate(int16_t* cur, int16_t target)
{
    int16_t diff;
    int16_t step;

    if (!cur || *cur == target)
        return 0;

    diff = (int16_t)(target - *cur);
    step = (int16_t)(diff / 2);
    if (step == 0)
        step = (diff > 0) ? 1 : -1;

    *cur = (int16_t)(*cur + step);
    return 1;
}

void MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t fullRedraw)
{
    uint8_t column;

    if (!title)
        return;

    column = OLEDGetCenterColumn(title);

    if (fullRedraw)
    {
        OLEDClear(&oled);
        OLEDShowString(&oled, 1, column, title);
        mainBlink.visible = 1;
        mainBlink.lastTick = GetTimerTick();
        return;
    }

    if (blinkTime == 0)
        return;

    if (MenuBlinkUpdate(&mainBlink, blinkTime))
        OLEDShowLine(&oled, 1, column, title, 0);
    else
        OLEDShowLine(&oled, 1, 1, "", 0);
}

void MenuShowSubtitle(const char* text, uint32_t blinkTime)
{
    if (!text || !MenuBlinkUpdate(&subtitleBlink, blinkTime))
    {
        OLEDShowLine(&oled, 2, 1, "", 0);
        return;
    }

    OLEDShowLine(&oled, 2, OLEDGetCenterColumn(text), text, 0);
}

void MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime)
{
    uint8_t visible = (blinkTime == 0) ? 1U : MenuBlinkUpdate(&mainBlink, blinkTime);
    OLEDShowCharEx(&oled, line, column, visible ? '>' : ' ', 1);
}

void MenuShowList(const char* const* items, uint8_t count, uint8_t index, MenuListAnim* anim, uint8_t fullRedraw)
{
    uint8_t i;
    int16_t targetY;
    uint8_t moved = 0;

    if (!items || !anim || index >= count)
        return;

    targetY = (int16_t)((2U + index) * 8U);

    if (fullRedraw)
    {
        anim->curY = targetY;
        anim->drawn = 0;
    }
    else
    {
        moved = MenuAnimUpdate(&anim->curY, targetY);
    }

    if (moved || !anim->drawn)
    {
        for (i = 0; i < count; i++)
            OLEDShowLine(&oled, (uint8_t)(3U + i), 4, items[i], 0);
        OLEDInvertRows(&oled, (uint8_t)anim->curY, 8U);
        anim->drawn = 1;
    }

    if (anim->curY == targetY)
        MenuShowSign((uint8_t)(3U + index), 2, 500);
}

void MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4)
{
    const char* labels[4] = { label1, label2, label3, label4 };
    char line[20];
    uint8_t i;
    uint8_t pos = 0;

    for (i = 0; i < 4; i++)
    {
        const char* text = (labels[i] && labels[i][0] && labels[i][1]) ? labels[i] : "--";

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
