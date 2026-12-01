#include "MenuCore.h"
#include "MenuPage.h"
#include "MenuAnim.h"
#include "Board.h"
#include "Key.h"
#include "MenuView.h"
#include "Scheduler.h"
#include "Timer.h"

static Key* const menuKeys[4] = { &key3, &key4, &key2, &key1 };
static MenuPage currentPage;
static uint8_t isChanged;
static MenuSlide pageSlide;
static uint8_t isPending;

static MenuKey MenuGetPressedKey(uint8_t discard)
{
    uint8_t i;
    MenuKey key = menuKeyNone;

    for (i = 0; i < 4; i++)
    {
        if (KeyTakePressed(menuKeys[i]) && !discard && key == menuKeyNone)
            key = (MenuKey)(menuKeyConfirm + i);
    }
    return key;
}

uint8_t MenuInit()
{
    currentPage = menuPageSelection;
    isChanged = 1;
    pageSlide = (MenuSlide){0};
    isPending = 0;
    MenuPageInit();
    return TaskRegister(20, MenuTask);
}

void MenuTask()
{
    MenuKey key = MenuGetPressedKey(isPending || pageSlide.isActive);
    MenuPage nextPage;
    uint8_t isFullRedraw;

    if (isPending)
    {
        MenuPageProcess(currentPage, menuKeyNone, 1);
        MenuViewCaptureTarget();
        MenuViewSlide(0);
        MenuSlideStart(&pageSlide, 0, pageSlide.target, TimerGetTick(), 200);
        isPending = 0;
        isChanged = 0;
        return;
    }
    if (pageSlide.isActive)
    {
        MenuSlideUpdate(&pageSlide, TimerGetTick());
        MenuViewSlide(pageSlide.current);
        if (!pageSlide.isActive)
            MenuViewResume();
        return;
    }

    isFullRedraw = isChanged;
    isChanged = 0;
    nextPage = MenuPageProcess(currentPage, key, isFullRedraw);
    if (nextPage != currentPage)
        MenuSwitchPage(nextPage);
}

MenuPage MenuGetPage()
{
    return currentPage;
}

void MenuSwitchPage(MenuPage nextPage)
{
    if (nextPage >= menuPageCount || nextPage == currentPage || isPending || pageSlide.isActive)
        return;

    MenuViewCaptureSource();
    pageSlide.target = nextPage == menuPageSelection ? -128 : 128;
    isPending = 1;
    currentPage = nextPage;
    MenuPageOnEnter(nextPage);
}

void MenuRequestRedraw()
{
    isChanged = 1;
}
