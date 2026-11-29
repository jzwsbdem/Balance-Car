#include "CarMenuPages.h"
#include "Board.h"
#include "OLED.h"
#include "Timer.h"

static const char* const selectionItems[5] = { "MODE I", "MODE II", "MODE III", "MODE IV", "MODE V" };
static const char* const selectionDescriptions[5] = { "Balance Hold", "Single Loop", "Figure Eight", "Path Replay", "Remote Control" };
static const char* const mode4Items[5] = { "Record", "Replay", "Save", "Load", "Reset" };

static uint8_t selectedIndex;
static MenuListAnim selectionAnim;

static uint8_t mode4Index;
static MenuListAnim mode4Anim;
static MenuMode4State mode4State;
static const char* mode4Notice;
static uint32_t mode4NoticeTick;

void MenuPagesInit()
{
    selectedIndex = 0;
    selectionAnim.curY = 16;
    selectionAnim.drawn = 0;
    mode4Index = 0;
    mode4Anim.curY = 16;
    mode4Anim.drawn = 0;
    mode4State = menuMode4Idle;
    mode4Notice = 0;
    mode4NoticeTick = 0;
}

void MenuPagesOnEnter(MenuPage page)
{
    if (page == menuPageMode4)
    {
        mode4Index = 0;
        mode4Anim.curY = 16;
        mode4Anim.drawn = 0;
        mode4State = menuMode4Idle;
        mode4Notice = 0;
    }
}

void MenuSelectionPage(MenuKey key, uint8_t fullRedraw)
{
    switch (key)
    {
        default: break;
        case menuKeyConfirm:
            MenuSwitchPage((MenuPage)(menuPageMode1 + selectedIndex));
            return;
        case menuKeyUp: selectedIndex = MenuIndexPrev(selectedIndex, 5); break;
        case menuKeyDown: selectedIndex = MenuIndexNext(selectedIndex, 5); break;
    }

    MenuShowTitle("- Selection -", 500, fullRedraw);
    MenuShowSubtitle(selectionDescriptions[selectedIndex], 0);
    MenuShowButtonConfig("DN", "UP", "OK", NULL);
    MenuShowList(selectionItems, 5, selectedIndex, &selectionAnim, fullRedraw);
}

void MenuMode1Page(MenuKey key, uint8_t fullRedraw)
{
    if (key == menuKeyBack)
    {
        MenuSwitchPage(menuPageSelection);
        return;
    }

    MenuShowTitle(selectionDescriptions[0], 0, fullRedraw);
    MenuShowButtonConfig("WK", "SL", NULL, "BK");
}

void MenuMode2Page(MenuKey key, uint8_t fullRedraw)
{
    if (key == menuKeyBack)
    {
        MenuSwitchPage(menuPageSelection);
        return;
    }

    MenuShowTitle(selectionDescriptions[1], 0, fullRedraw);
    MenuShowButtonConfig("WK", "SL", NULL, "BK");
}

void MenuMode3Page(MenuKey key, uint8_t fullRedraw)
{
    if (key == menuKeyBack)
    {
        MenuSwitchPage(menuPageSelection);
        return;
    }

    MenuShowTitle(selectionDescriptions[2], 0, fullRedraw);
    MenuShowButtonConfig("WK", "SL", NULL, "BK");
}

void MenuMode4Confirm(uint32_t now)
{
    mode4Notice = 0;

    switch (mode4Index)
    {
        default: break;
        case 0: mode4State = menuMode4Recording; break;
        case 1: mode4State = menuMode4Replaying; break;
        case 2: mode4Notice = "Saved"; mode4NoticeTick = now; break;
        case 3: mode4Notice = "Loaded"; mode4NoticeTick = now; break;
        case 4:
            mode4State = menuMode4Reset;
            MenuShowButtonConfig("RM", "FL", NULL, "BK");
            OLEDShowPopup(&oled, "Reset Path?", "1:RM 2:FL 4:BK");
            break;
    }
}

void MenuMode4Page(MenuKey key, uint8_t fullRedraw)
{
    uint32_t now = GetTimerTick();

    switch (mode4State)
    {
        case menuMode4Idle:
            switch (key)
            {
                default: break;
                case menuKeyBack: MenuSwitchPage(menuPageSelection); return;
                case menuKeyUp: mode4Index = MenuIndexPrev(mode4Index, 5); break;
                case menuKeyDown: mode4Index = MenuIndexNext(mode4Index, 5); break;
                case menuKeyConfirm: MenuMode4Confirm(now); break;
            }
            if (mode4State == menuMode4Reset)
                return;
            break;

        case menuMode4Reset:
            switch (key)
            {
                default: return;
                case menuKeyDown: mode4Notice = "RAM Cleared"; mode4NoticeTick = now; break;
                case menuKeyUp: mode4Notice = "Flash Erased"; mode4NoticeTick = now; break;
                case menuKeyBack: break;
            }
            mode4State = menuMode4Idle;
            MenuRequestRedraw();
            return;

        default:
            if (key == menuKeyBack)
            {
                mode4State = menuMode4Idle;
                mode4Notice = 0;
            }
            break;
    }

    if (mode4Notice && now - mode4NoticeTick >= 1000U)
        mode4Notice = 0;

    MenuShowTitle(selectionDescriptions[3], 0, fullRedraw);

    switch (mode4State)
    {
        default:
        case menuMode4Idle:
            MenuShowSubtitle(mode4Notice ? mode4Notice : "-----", 0);
            MenuShowButtonConfig("DN", "UP", (mode4Index < 2) ? "ST" : "OK", "BK");
            break;
        case menuMode4Recording:
            MenuShowSubtitle("Recording", 300);
            MenuShowButtonConfig(NULL, NULL, NULL, "FI");
            break;
        case menuMode4Replaying:
            MenuShowSubtitle("Replaying", 300);
            MenuShowButtonConfig(NULL, NULL, NULL, "BK");
            break;
    }

    MenuShowList(mode4Items, 5, mode4Index, &mode4Anim, fullRedraw);
}

void MenuMode5Page(MenuKey key, uint8_t fullRedraw)
{
    if (key == menuKeyBack)
    {
        MenuSwitchPage(menuPageSelection);
        return;
    }

    MenuShowTitle(selectionDescriptions[4], 0, fullRedraw);
    MenuShowButtonConfig(NULL, NULL, NULL, "BK");
}
