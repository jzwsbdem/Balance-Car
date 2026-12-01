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
static uint8_t pageChanged;
static MenuSlide pageSlide;
static uint8_t pageSlidePending;

static MenuKey MenuGetPressedKey(uint8_t discard)
{
    uint8_t i;
    MenuKey key = menuKeyNone;

    for (i = 0; i < 4; i++)
    {
        if (KeyIsPressedEvent(menuKeys[i]) && !discard && key == menuKeyNone)
            key = (MenuKey)(menuKeyConfirm + i);
    }
    return key;
}

uint8_t MenuInit()
{
    currentPage = menuPageSelection;
    pageChanged = 1;
    pageSlide = (MenuSlide){0};
    pageSlidePending = 0;
    MenuPageInit();
    return TaskRegister(20, MenuTask);
}

void MenuTask()
{
    MenuKey key = MenuGetPressedKey(pageSlidePending || pageSlide.active);
    MenuPage nextPage;
    uint8_t fullRedraw;

    if (pageSlidePending)
    {
        MenuPageProcess(currentPage, menuKeyNone, 1);
        MenuViewCaptureTarget();
        MenuViewSlide(0);
        MenuSlideStart(&pageSlide, 0, pageSlide.target, GetTimerTick(), 200);
        pageSlidePending = 0;
        pageChanged = 0;
        return;
    }
    if (pageSlide.active)
    {
        MenuSlideUpdate(&pageSlide, GetTimerTick());
        MenuViewSlide(pageSlide.current);
        if (!pageSlide.active)
            MenuViewResume();
        return;
    }

    fullRedraw = pageChanged;
    pageChanged = 0;
    nextPage = MenuPageProcess(currentPage, key, fullRedraw);
    if (nextPage != currentPage)
        MenuSwitchPage(nextPage);
}

MenuPage MenuGetPage()
{
    return currentPage;
}

void MenuSwitchPage(MenuPage nextPage)
{
    if (nextPage >= menuPageCount || nextPage == currentPage ||
        pageSlidePending || pageSlide.active)
        return;

    MenuViewCaptureSource();
    pageSlide.target = nextPage == menuPageSelection ? -128 : 128;
    pageSlidePending = 1;
    currentPage = nextPage;
    MenuPageOnEnter(nextPage);
}

void MenuRequestRedraw()
{
    pageChanged = 1;
}
