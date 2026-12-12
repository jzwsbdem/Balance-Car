#include "PageRemote.h"
#include "LogicRemote.h"
#include "PageMotion.h"
#include "Timer.h"
#include <stddef.h>
#include <stdio.h>

static char linkText[22];
static char thrText[22];
static char turnText[22];
static char spdText[22];
static const char* const subtitles[] =
{
    "Start Remote",
    "Stop Remote",
    "View Status",
    "Adjust Settings",
    "Calibrate Gyro"
};

static const char* PageRemoteSubtitle(uint8_t index);
static void PageRemoteEnter(MenuPage previousPage);
static void PageRemoteReadStatus(MenuStatusData* status);
static uint8_t PageRemoteCanLeave(MenuPage nextPage);
static void EnterRemoteStart();
static void EnterRemoteStop();
static void EnterRemoteCalibrate();

static const MenuItem items[] =
{
    { "Start", pageCount, EnterRemoteStart },
    { "Stop", pageCount, EnterRemoteStop },
    { "Status", pageRemoteStatus, NULL },
    { "Settings", pageRemoteSettings, NULL },
    { "Calibrate", pageCount, EnterRemoteCalibrate }
};

const MenuPageConfig pageRemoteConfig =
{
    .title = "Remote Control",
    .items = items,
    .count = 5,
    .subtitle = PageRemoteSubtitle,
    .onEnter = PageRemoteEnter,
    .onUpdate = PageMotionUpdateCalibration,
    .canLeave = PageRemoteCanLeave
};

static const MenuItem statusItems[] =
{
    { "Remote Status", pageRemoteDetails, NULL },
    { "Errors", pageReporter, NULL }
};

const MenuPageConfig pageRemoteStatusConfig =
{
    .title = "Status",
    .items = statusItems,
    .count = sizeof(statusItems) / sizeof(statusItems[0])
};

const MenuPageConfig pageRemoteDetailsConfig =
{
    .title = "Remote Status",
    .readStatus = PageRemoteReadStatus
};

static void PageRemoteEnter(MenuPage previousPage)
{
    PageMotionPrepare(previousPage);
}

static void PageRemoteReadStatus(MenuStatusData* status)
{
    const LogicRemoteData* data = LogicRemoteGet();
    const BalanceData* balance = BalanceGet();
    const char* stateStr = "Stopped";

    if (data->state == remoteFault || balance->state == balanceFault)
        stateStr = "Fault";
    else if (data->state == remoteWaiting)
        stateStr = "Balancing...";
    else if (data->state == remoteRunning)
        stateStr = data->isPositionSet ? "Holding" : "Driving";

    if (data->isLinked)
        snprintf(linkText, sizeof(linkText), "%s %lu ms",
            data->source == remoteSourceWeb ? "WEB" : "BT",
            (unsigned long)(TimerGetTick() - data->lastCommandTick));
    else
        snprintf(linkText, sizeof(linkText), "Link: %s", data->isActive ? "IDLE" : "OFF");
    snprintf(thrText, sizeof(thrText), "Thr: %d%%", (int)(data->throttle * 100.0f));
    snprintf(turnText, sizeof(turnText), "Turn: %d%%", (int)(data->turn * 100.0f));
    MenuFormatValue(spdText, "Spd m/s", balance->currentSpeed, data->state == remoteRunning);

    *status = (MenuStatusData){ .title = pageRemoteDetailsConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    status->lines[0] = stateStr;
    status->lines[1] = linkText;
    status->lines[2] = thrText;
    status->lines[3] = turnText;
    status->lines[4] = spdText;
}

static void EnterRemoteStart()
{
    if (!PageMotionStart())
        return;
    switch (LogicRemoteGetState())
    {
        case remoteWaiting: MenuNotify("Balancing..."); break;
        case remoteRunning: MenuNotify("Running"); break;
        default: MenuNotify("Start failed"); break;
    }
}

static void EnterRemoteStop()
{
    PageMotionStop();
}

static void EnterRemoteCalibrate()
{
    PageMotionCalibrate();
}

static const char* PageRemoteSubtitle(uint8_t index)
{
    const LogicRemoteData* data = LogicRemoteGet();

    if (index == 0U && data->state != remoteIdle)
        return data->state == remoteWaiting ? "Balancing..." : (data->isPositionSet ? "Holding" : "Driving");
    return subtitles[index];
}

static uint8_t PageRemoteCanLeave(MenuPage nextPage)
{
    return PageMotionCanLeave(nextPage, pageRemoteStatus, pageRemoteSettings);
}
