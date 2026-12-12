#include "PageLoop1.h"
#include "LogicLoop1.h"
#include "PageMotion.h"
#include <stddef.h>
#include <stdio.h>

static char elapsedText[22];
static char distanceText[22];
static char yawText[22];
static const char* const states[] =
{
    "Stopped", "Balancing...", "Ready", "AB", "BC", "CD", "DA", "Stopping", "Finished", "Fault"
};
static const char* const subtitles[] =
{
    "Start Single Loop",
    "Stop Single Loop",
    "View Status",
    "Adjust Settings",
    "Calibrate Gyro"
};

static const char* PageLoop1Subtitle(uint8_t index);
static void PageLoop1Enter(MenuPage previousPage);
static void PageLoop1ReadStatus(MenuStatusData* status);
static uint8_t PageLoop1CanLeave(MenuPage nextPage);
static void EnterLoop1Start();
static void EnterLoop1Stop();
static void EnterLoop1Calibrate();

static const MenuItem items[] =
{
    { "Start", pageCount, EnterLoop1Start },
    { "Stop", pageCount, EnterLoop1Stop },
    { "Status", pageLoop1Status, NULL },
    { "Settings", pageLoop1Settings, NULL },
    { "Calibrate", pageCount, EnterLoop1Calibrate }
};

const MenuPageConfig pageLoop1Config =
{
    .title = "Single Loop",
    .items = items,
    .count = 5,
    .subtitle = PageLoop1Subtitle,
    .onEnter = PageLoop1Enter,
    .onUpdate = PageMotionUpdateCalibration,
    .canLeave = PageLoop1CanLeave
};

static const MenuItem statusItems[] =
{
    { "Run Status", pageLoop1Details, NULL },
    { "Errors", pageReporter, NULL }
};

const MenuPageConfig pageLoop1StatusConfig =
{
    .title = "Status",
    .items = statusItems,
    .count = sizeof(statusItems) / sizeof(statusItems[0])
};

const MenuPageConfig pageLoop1DetailsConfig =
{
    .title = "Loop Status",
    .readStatus = PageLoop1ReadStatus
};

static const char* PageLoop1Error(LogicLoop1Error error)
{
    return error == ERR_NONE ? NULL : ReporterGetInfo(reporterLoop1, error)->reason;
}

static void PageLoop1ReadStatus(MenuStatusData* status)
{
    const LogicLoop1Data* data = LogicLoop1Get();
    uint8_t isRacing = data->state >= loop1SegAB && data->state <= loop1SegDA;

    snprintf(elapsedText, sizeof(elapsedText), "%lu.%01lu s", (unsigned long)(data->elapsedMs / 1000U), (unsigned long)(data->elapsedMs / 100U % 10U));
    *status = (MenuStatusData){ .title = pageLoop1DetailsConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    status->lines[0] = states[data->state];
    status->lines[1] = elapsedText;
    status->lines[2] = PageLoop1Error(data->error);
    MenuFormatValue(distanceText, "Dist m", data->segmentDistance, isRacing);
    MenuFormatValue(yawText, "Turn deg", data->segmentYaw * 57.2957795f, isRacing);
    if (data->isGoalValid)
    {
        MenuFormatValue(distanceText, "Arc err m", data->goalError, 1);
        MenuFormatValue(yawText, "Yaw err deg", data->goalYawError * 57.2957795f, 1);
    }
    status->lines[3] = distanceText;
    status->lines[4] = yawText;
    status->lines[5] = !isRacing ? NULL : (!data->isGreyValid ? "Grey invalid" : (data->isLineDetected ? "Line detected" : "No line"));
}

static void PageLoop1Enter(MenuPage previousPage)
{
    PageMotionPrepare(previousPage);
}

static void EnterLoop1Start()
{
    if (!PageMotionStart())
        return;
    switch (LogicLoop1GetState())
    {
        case loop1Waiting: MenuNotify("Balancing..."); break;
        case loop1Ready:
        case loop1Finished:
        case loop1Fault: MenuNotify(PageLoop1Error(LogicLoop1Get()->error)); break;
        case loop1SegAB:
        case loop1SegBC:
        case loop1SegCD:
        case loop1SegDA:
        case loop1Stopping: MenuNotify("Running"); break;
        default: MenuNotify("Start failed"); break;
    }
}

static void EnterLoop1Stop()
{
    PageMotionStop();
}

static void EnterLoop1Calibrate()
{
    PageMotionCalibrate();
}

static const char* PageLoop1Subtitle(uint8_t index)
{
    const LogicLoop1Data* data = LogicLoop1Get();

    if (index == 0U && data->state != loop1Idle)
        return states[data->state];
    return subtitles[index];
}

static uint8_t PageLoop1CanLeave(MenuPage nextPage)
{
    return PageMotionCanLeave(nextPage, pageLoop1Status, pageLoop1Settings);
}
