#include "MenuCore.h"
#include "MenuConfig.h"
#include "MenuAnim.h"
#include "MenuView.h"
#include "Board.h"
#include "Key.h"
#include "Scheduler.h"
#include "Timer.h"
#include "Reporter.h"
#include <stddef.h>

#define MENU_NOTICE_MS 2000U
#define MENU_PAGE_SLIDE_MS 200U

static MenuPage currentPage;
static MenuPage history[MENU_HISTORY_COUNT];
static uint8_t historyCount;

static void MenuChangePage(MenuPage nextPage, uint8_t isReturning);
static uint8_t isChanged;
static MenuSlide pageSlide;
static uint8_t isPending;
static uint8_t isBackPending;

static uint8_t indexes[pageCount];
static uint8_t isEditing;
static uint8_t isApplyFailed;
static float editValue;
static uint32_t statusTick;
static char labels[5][22];
static const char* texts[5];
static const char* notice;
static uint32_t noticeTick;
static const char* popupLine1;
static const char* popupLine2;
static uint32_t popupTick;
static uint32_t popupTime;
static uint8_t isPopupChanged;
static uint32_t lastReportSequence;

static void MenuOnEnter()
{
    MenuViewResume();
    notice = NULL;
    popupLine1 = NULL;
    isEditing = 0;
    isApplyFailed = 0;
    statusTick = TimerGetTick() - 200U;
}

static MenuPage MenuProcessKey(const MenuPageConfig* config, MenuKey key, uint8_t* isFullRedraw)
{
    const MenuParameter* parameter;
    const MenuItem* item;
    uint8_t index = indexes[currentPage];

    if (isEditing)
    {
        if (key == menuKeyConfirm)
        {
            isApplyFailed = !config->writeValue(config->context, index, editValue);
            isEditing = isApplyFailed;
            *isFullRedraw = 1;
            return currentPage;
        }
        if (key != menuKeyUp && key != menuKeyDown)
            return currentPage;

        parameter = config->readParameter(config->context, index);
        editValue += key == menuKeyUp ? parameter->step : -parameter->step;
        if (editValue > parameter->max)
            editValue = parameter->max;
        if (editValue < parameter->min)
            editValue = parameter->min;
        *isFullRedraw = 1;
        return currentPage;
    }

    if (key == menuKeyUp)
        index = index ? index - 1U : config->count - 1U;
    if (key == menuKeyDown)
        index = (index + 1U) % config->count;
    indexes[currentPage] = index;
    if (key != menuKeyConfirm)
        return currentPage;
    if (config->readParameter)
    {
        isEditing = config->readValue(config->context, index, &editValue);
        isApplyFailed = !isEditing;
        return currentPage;
    }

    item = &config->items[index];
    if (item->target != pageCount)
        return item->target;
    if (item->action)
        item->action();
    return currentPage;
}

static void MenuDrawPage(const MenuPageConfig* config, uint8_t isFullRedraw)
{
    const MenuParameter* parameter;
    const char* subtitle = NULL;
    float value;
    uint8_t index = indexes[currentPage];
    uint8_t i;
    uint8_t isValueValid;
    uint8_t isConfirmEnabled;

    for (i = 0; i < config->count; i++)
    {
        if (!config->readParameter)
        {
            texts[i] = config->items[i].text;
            continue;
        }

        parameter = config->readParameter(config->context, i);
        isValueValid = config->readValue(config->context, i, &value);
        if (isEditing && i == index)
            value = editValue;
        MenuFormatValue(labels[i], parameter->name, isValueValid ? value : 0.0f, isValueValid);
        texts[i] = labels[i];
    }
    MenuShowList(texts, config->count, index, isFullRedraw);
    MenuShowTitle(config->title, config->titleBlinkMs, isFullRedraw);
    if (config->readParameter)
    {
        parameter = config->readParameter(config->context, index);
        subtitle = isApplyFailed ? "Apply failed" : (isEditing ? "Editing" : (parameter->unit ? parameter->unit : "Select parameter"));
    }
    else if (config->subtitle)
        subtitle = config->subtitle(index);
    if (notice && TimerGetTick() - noticeTick < MENU_NOTICE_MS)
        subtitle = notice;
    else
        notice = NULL;
    MenuShowSubtitle(subtitle, 0);
    isConfirmEnabled = config->readParameter || config->items[index].target != pageCount || config->items[index].action;
    MenuShowButtonConfig(isEditing ? "- " : "DN", isEditing ? "+ " : "UP", isConfirmEnabled ? "OK" : NULL, historyCount ? "BK" : NULL);
}

static MenuPage MenuProcess(MenuKey key, uint8_t isFullRedraw)
{
    MenuPage page = currentPage;
    const MenuPageConfig* config = MenuConfigGet(page);
    MenuStatusData status;
    MenuPage nextPage;

    if (!config)
        return currentPage;
    if (key == menuKeyBack && !isEditing)
    {
        if (!historyCount)
            return currentPage;
        return history[historyCount - 1U];
    }
    if (key == menuKeyBack)
    {
        isEditing = 0;
        isFullRedraw = 1;
    }
    if (config->readStatus)
    {
        if (!isFullRedraw && TimerGetTick() - statusTick < 200U)
            return currentPage;

        config->readStatus(&status);
        MenuShowStatus(&status, isFullRedraw);
        statusTick = TimerGetTick();
        return currentPage;
    }
    if (!config->count || config->count > 5U)
        return currentPage;

    nextPage = MenuProcessKey(config, key, &isFullRedraw);
    if (nextPage != page || currentPage != page)
        return nextPage;

    MenuDrawPage(config, isFullRedraw);
    return currentPage;
}

static uint8_t MenuProcessPopup(MenuKey key)
{
    if (!popupLine1)
        return 0;
    if (isPopupChanged)
    {
        MenuShowPopup(popupLine1, popupLine2);
        isPopupChanged = 0;
        return 1;
    }
    if (key != menuKeyConfirm && key != menuKeyBack && (!popupTime || TimerGetTick() - popupTick < popupTime))
        return 1;

    MenuPopup(NULL, NULL, 0);
    return 1;
}

static MenuKey MenuReadKey()
{
    MenuKey key = menuKeyNone;

    if (KeyTakePressed(&key4))
        key = menuKeyBack;
    if (KeyTakePressed(&key3) && key == menuKeyNone)
        key = menuKeyConfirm;
    if (KeyTakePressed(&key2) && key == menuKeyNone)
        key = menuKeyUp;
    if (KeyTakePressed(&key1) && key == menuKeyNone)
        key = menuKeyDown;

    return key;
}

uint8_t MenuInit()
{
    uint8_t i;

    currentPage = pageSelection;
    lastReportSequence = 0;
    historyCount = 0;
    isChanged = 1;
    pageSlide = (MenuSlide){0};
    isPending = 0;
    isBackPending = 0;
    for (i = 0; i < pageCount; i++)
        indexes[i] = 0;
    MenuViewInit(&oled);
    MenuOnEnter();
    return TaskRegisterPriority(20, MenuTask, taskPriorityBackground);
}

void MenuTask()
{
    MenuKey key = MenuReadKey();
    MenuPage nextPage;
    uint8_t isFullRedraw;

    if (key == menuKeyBack && (isPending || pageSlide.isActive))
        isBackPending = 1;

    if (isPending)
    {
        MenuProcess(menuKeyNone, 1);
        MenuViewCaptureTarget();
        MenuViewSlide(0);
        MenuSlideStart(&pageSlide, 0, pageSlide.target, TimerGetTick(), MENU_PAGE_SLIDE_MS);
        isPending = 0;
        isChanged = 0;
        return;
    }
    if (pageSlide.isActive)
    {
        if (MenuSlideUpdate(&pageSlide, TimerGetTick()))
            MenuViewSlide(pageSlide.current);
        if (!pageSlide.isActive)
            MenuViewResume();
        return;
    }

    if (isBackPending)
    {
        key = menuKeyBack;
        isBackPending = 0;
    }

    isFullRedraw = isChanged;
    isChanged = 0;
    if (MenuConfigGet(currentPage)->onUpdate)
        MenuConfigGet(currentPage)->onUpdate();
    ReporterData report;
    ReporterGet(&report);
    if (report.hasError && report.sequence != lastReportSequence)
    {
        const ReporterInfo* info = ReporterGetInfo(report.source, report.code);
        lastReportSequence = report.sequence;
        MenuPopup(info->reason, info->action, 0);

        key = menuKeyNone;
    }
    if (MenuProcessPopup(key))
        return;

    nextPage = MenuProcess(key, isFullRedraw);
    MenuProcessPopup(menuKeyNone);
    if (nextPage != currentPage)
        MenuChangePage(nextPage, key == menuKeyBack);
}

MenuPage MenuGetPage()
{
    return currentPage;
}

uint8_t MenuIsDisplayReady()
{
    return !isPending && !isBackPending && !(popupLine1 && isPopupChanged) && !isChanged &&
        !key1.isPressPending && !key2.isPressPending && !key3.isPressPending && !key4.isPressPending;
}

uint8_t MenuReadNavigation(uint8_t* data)
{
    uint8_t end = 0;
    uint8_t i;

    data[end++] = isEditing;
    for (i = 0; i < historyCount; i++)
    {
        data[end++] = (uint8_t)history[i];
        data[end++] = indexes[history[i]];
    }
    return end;
}

MenuPage MenuGetModePage()
{
    MenuPage page = historyCount > 1U ? history[1] : currentPage;
    return page >= pageHold && page <= pageRemote ? page : pageSelection;
}

static void MenuChangePage(MenuPage nextPage, uint8_t isReturning)
{
    MenuPage previousPage = currentPage;
    const MenuPageConfig* config = MenuConfigGet(previousPage);
    const MenuPageConfig* target;

    if (nextPage >= pageCount || nextPage == currentPage || isPending || pageSlide.isActive)
        return;

    target = MenuConfigGet(nextPage);
    if (!target)
        return;
    if (!isReturning && historyCount >= MENU_HISTORY_COUNT)
        return;

    if (config->canLeave && !config->canLeave(nextPage))
        return;
    if (isReturning && config->onBack)
        config->onBack();

    MenuViewCaptureSource();
    if (isReturning)
        historyCount--;
    else
        history[historyCount++] = currentPage;
    pageSlide.target = isReturning ? -128 : 128;
    isPending = 1;
    currentPage = nextPage;
    MenuOnEnter();
    if (target->onEnter)
        target->onEnter(previousPage);
}

void MenuRequestRedraw()
{
    isChanged = 1;
}

void MenuSwitchPage(MenuPage nextPage)
{
    MenuChangePage(nextPage, 0);
}

void MenuNotify(const char* text)
{
    notice = text;
    noticeTick = TimerGetTick();
}

void MenuPopup(const char* line1, const char* line2, uint32_t displayTime)
{
    popupLine1 = line1;
    popupLine2 = line2;
    popupTick = TimerGetTick();
    popupTime = displayTime;
    isPopupChanged = 1;
    if (!line1)
    {
        MenuViewResume();
        isChanged = 1;
    }
}
