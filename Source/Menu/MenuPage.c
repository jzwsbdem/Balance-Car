#include "MenuPage.h"
#include "MenuView.h"
#include <stddef.h>

static const char* const selectionItems[5] = { "MODE I", "MODE II", "MODE III", "MODE IV", "MODE V" };
static const char* const selectionDescriptions[5] = { "Balance Hold", "Single Loop", "Figure Eight", "Path Replay", "Remote Control" };
static const char* const optionItems[5] = { "Option1", "Option2", "Option3", "Option4", "Option5" };

static uint8_t selectionIndex;
static uint8_t optionIndexes[5];

static uint8_t MenuIndexPrev(uint8_t index, uint8_t count)
{
    return (index == 0) ? (uint8_t)(count - 1U) : (uint8_t)(index - 1U);
}

static uint8_t MenuIndexNext(uint8_t index, uint8_t count)
{
    return (uint8_t)((index + 1U) % count);
}

void MenuPageInit()
{
    uint8_t i;

    MenuViewInit();
    selectionIndex = 0;
    for (i = 0; i < 5; i++)
        optionIndexes[i] = 0;
}

void MenuPageOnEnter(MenuPage page)
{
    MenuViewResume();
    if (page >= menuPageMode1 && page < menuPageCount)
        optionIndexes[page - menuPageMode1] = 0;
}

static MenuPage MenuSelectionPage(MenuKey key, uint8_t isFullRedraw)
{
    switch (key)
    {
        default: break;
        case menuKeyConfirm:
            return (MenuPage)(menuPageMode1 + selectionIndex);
        case menuKeyUp: selectionIndex = MenuIndexPrev(selectionIndex, 5); break;
        case menuKeyDown: selectionIndex = MenuIndexNext(selectionIndex, 5); break;
    }

    MenuShowList(selectionItems, 5, selectionIndex, isFullRedraw);
    MenuShowTitle("- Selection -", 500, isFullRedraw);
    MenuShowSubtitle(selectionDescriptions[selectionIndex], 0);
    MenuShowButtonConfig("DN", "UP", "OK", NULL);
    return menuPageSelection;
}

static MenuPage MenuModePage(MenuPage page, MenuKey key, uint8_t isFullRedraw)
{
    uint8_t modeIndex = (uint8_t)(page - menuPageMode1);
    uint8_t* index = &optionIndexes[modeIndex];

    switch (key)
    {
        default: break;
        case menuKeyBack: return menuPageSelection;
        case menuKeyUp: *index = MenuIndexPrev(*index, 5); break;
        case menuKeyDown: *index = MenuIndexNext(*index, 5); break;
    }

    MenuShowList(optionItems, 5, *index, isFullRedraw);
    MenuShowTitle(selectionDescriptions[modeIndex], 0, isFullRedraw);
    MenuShowButtonConfig("DN", "UP", NULL, "BK");
    return page;
}

MenuPage MenuPageProcess(MenuPage page, MenuKey key, uint8_t isFullRedraw)
{
    if (page == menuPageSelection)
        return MenuSelectionPage(key, isFullRedraw);

    if (page >= menuPageMode1 && page < menuPageCount)
        return MenuModePage(page, key, isFullRedraw);

    return page;
}
