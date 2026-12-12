#include "PageHold.h"
#include "LogicHold.h"
#include "PageMotion.h"
#include <stddef.h>

static char statusLines[4][22];
static const char* const subtitles[] =
{
    "Start Balance",
    "Stop Balance",
    "View Status",
    "Adjust Settings",
    "Calibrate Gyro"
};

static const char* PageHoldSubtitle(uint8_t index);
static void PageHoldEnter(MenuPage previousPage);
static void PageHoldReadStatus(MenuStatusData* status);
static uint8_t PageHoldCanLeave(MenuPage nextPage);
static void EnterHoldStart();
static void EnterHoldStop();
static void EnterHoldCalibrate();

static const MenuItem items[] =
{
    { "Start", pageCount, EnterHoldStart },
    { "Stop", pageCount, EnterHoldStop },
    { "Status", pageStatus, NULL },
    { "Settings", pageSettings, NULL },
    { "Calibrate", pageCount, EnterHoldCalibrate }
};

const MenuPageConfig pageHoldConfig =
{
    .title = "Balance Hold",
    .items = items,
    .count = 5,
    .subtitle = PageHoldSubtitle,
    .onEnter = PageHoldEnter,
    .onUpdate = PageMotionUpdateCalibration,
    .canLeave = PageHoldCanLeave
};

static const MenuItem statusItems[] =
{
    { "Hold Status", pageHoldStatus, NULL },
    { "PID Monitor", pagePIDMonitor, NULL },
    { "Errors", pageReporter, NULL }
};

const MenuPageConfig pageHoldStatusMenuConfig =
{
    .title = "Status",
    .items = statusItems,
    .count = sizeof(statusItems) / sizeof(statusItems[0])
};

const MenuPageConfig pageHoldStatusConfig =
{
    .title = "Hold Status",
    .readStatus = PageHoldReadStatus
};

static void PageHoldEnter(MenuPage previousPage)
{
    PageMotionPrepare(previousPage);
}

static void PageHoldReadStatus(MenuStatusData* status)
{
    const BalanceData* balance = BalanceGet();
    const LogicHoldData* hold = LogicHoldGet();
    uint8_t isHolding = hold->isPositionSet && balance->state == balanceRunning;

    MenuFormatValue(statusLines[0], "Target m", hold->targetPosition, isHolding);
    MenuFormatValue(statusLines[1], "Current m", balance->currentPosition, balance->state == balanceRunning);
    MenuFormatValue(statusLines[2], "Error m", hold->targetPosition - balance->currentPosition, isHolding);
    MenuFormatValue(statusLines[3], "Cmd m/s", hold->targetSpeed, isHolding);
    *status = (MenuStatusData){ .title = pageHoldStatusConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    status->lines[0] = balance->state == balanceFault ? "Fault" : (isHolding ? "Holding" : (hold->isActive ? "Balancing..." : "Stopped"));
    status->lines[1] = statusLines[0];
    status->lines[2] = statusLines[1];
    status->lines[3] = statusLines[2];
    status->lines[4] = statusLines[3];
}

static void EnterHoldStart()
{
    if (!PageMotionStart())
        return;
    switch (LogicHoldGetState())
    {
        case balanceWaiting: MenuNotify("Waiting to start..."); break;
        case balanceRunning: MenuNotify("Running"); break;
        default: MenuNotify("Start failed"); break;
    }
}

static void EnterHoldStop()
{
    PageMotionStop();
}

static void EnterHoldCalibrate()
{
    PageMotionCalibrate();
}

static const char* PageHoldSubtitle(uint8_t index)
{
    return subtitles[index];
}

static uint8_t PageHoldCanLeave(MenuPage nextPage)
{
    return PageMotionCanLeave(nextPage, pageStatus, pageSettings);
}
