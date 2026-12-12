#include "PageSelection.h"
#include "Car.h"
#include <stddef.h>

static const char* PageSelectionSubtitle(uint8_t index);
static uint8_t PageSelectionCanLeave(MenuPage nextPage);

static const char* const subtitles[] =
{
    "Balance Hold",
    "Single Loop",
    "Figure Eight",
    "Path Replay",
    "Remote Control"
};

static const MenuItem selectionItems[] =
{
    { "MODE I", pageHold, NULL },
    { "MODE II", pageLoop1, NULL },
    { "MODE III", pageLoop2, NULL },
    { "MODE IV", pageReplay, NULL },
    { "MODE V", pageRemote, NULL }
};

const MenuPageConfig pageSelectionConfig =
{
    .title = "- Selection -",
    .titleBlinkMs = 500,
    .items = selectionItems,
    .count = 5,
    .canLeave = PageSelectionCanLeave,
    .subtitle = PageSelectionSubtitle
};

static const char* PageSelectionSubtitle(uint8_t index)
{
    return subtitles[index];
}

static uint8_t PageSelectionCanLeave(MenuPage nextPage)
{
    CarMode mode;
    switch (nextPage)
    {
        case pageHold: mode = carHold; break;
        case pageLoop1: mode = carLoop1; break;
        case pageLoop2: mode = carLoop2; break;
        case pageReplay: mode = carReplay; break;
        case pageRemote: mode = carRemote; break;
        default: return 0;
    }
    if (CarSelectMode(mode) == carOk)
        return 1;
    MenuNotify("Stop before switch");
    return 0;
}
