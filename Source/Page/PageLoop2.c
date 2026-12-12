#include "PageLoop2.h"
#include "LogicLoop2.h"
#include "PageMotion.h"
#include "MathUtil.h"
#include <stddef.h>
#include <stdio.h>

static char stateText[22];
static char elapsedText[22];
static char distanceText[22];
static char yawText[22];
static const char* const states[] =
{
    "Stopped", "Balancing...", "Ready", "Align A", "AC", "Align C", "CB",
    "Align B", "BD", "Align D", "DA", "Stopping", "Finished", "Fault"
};
static const char* const subtitles[] =
{
    "Start Figure Eight",
    "Stop Figure Eight",
    "View Status",
    "Adjust Settings",
    "Calibrate Gyro"
};

static const char* PageLoop2Subtitle(uint8_t index);
static void PageLoop2Enter(MenuPage previousPage);
static void PageLoop2ReadStatus(MenuStatusData* status);
static uint8_t PageLoop2CanLeave(MenuPage nextPage);
static void EnterLoop2Start();
static void EnterLoop2Stop();
static void EnterLoop2Calibrate();

static const MenuItem items[] =
{
    { "Start", pageCount, EnterLoop2Start },
    { "Stop", pageCount, EnterLoop2Stop },
    { "Status", pageLoop2Status, NULL },
    { "Settings", pageLoop2Settings, NULL },
    { "Calibrate", pageCount, EnterLoop2Calibrate }
};

const MenuPageConfig pageLoop2Config =
{
    .title = "Figure Eight",
    .items = items,
    .count = 5,
    .subtitle = PageLoop2Subtitle,
    .onEnter = PageLoop2Enter,
    .onUpdate = PageMotionUpdateCalibration,
    .canLeave = PageLoop2CanLeave
};

static const MenuItem statusItems[] =
{
    { "Run Status", pageLoop2Details, NULL },
    { "Errors", pageReporter, NULL }
};

const MenuPageConfig pageLoop2StatusConfig =
{
    .title = "Status",
    .items = statusItems,
    .count = sizeof(statusItems) / sizeof(statusItems[0])
};

const MenuPageConfig pageLoop2DetailsConfig =
{
    .title = "Loop2 Status",
    .readStatus = PageLoop2ReadStatus
};

static const char* PageLoop2Error(LogicLoop2Error error)
{
    return error == ERR_NONE ? NULL : ReporterGetInfo(reporterLoop2, error)->reason;
}

static void PageLoop2ReadStatus(MenuStatusData* status)
{
    const LogicLoop2Data* data = LogicLoop2Get();
    uint8_t isRacing = data->state >= loop2AlignA && data->state <= loop2SegDA;

    if (data->currentLap > 0U)
        snprintf(stateText, sizeof(stateText), "%s L%u/%u", states[data->state], (unsigned)data->currentLap, (unsigned)data->targetLaps);
    else
        snprintf(stateText, sizeof(stateText), "%s", states[data->state]);

    snprintf(elapsedText, sizeof(elapsedText), "%lu.%01lu s", (unsigned long)(data->elapsedMs / 1000U), (unsigned long)(data->elapsedMs / 100U % 10U));
    *status = (MenuStatusData){ .title = pageLoop2DetailsConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    status->lines[0] = stateText;
    status->lines[1] = elapsedText;
    status->lines[2] = PageLoop2Error(data->error);
    MenuFormatValue(distanceText, "Dist m", data->segmentDistance, isRacing);
    if (data->isGoalValid)
        MenuFormatValue(distanceText, "Goal err m", data->goalError, 1);
    MenuFormatValue(yawText, "Turn deg", data->segmentYaw * MATH_RAD_TO_DEG, isRacing);
    status->lines[3] = distanceText;
    status->lines[4] = yawText;
    status->lines[5] = !isRacing ? NULL : (!data->isGreyValid ? "Grey invalid" : (data->isLineDetected ? "Line detected" : "No line"));
}

static void PageLoop2Enter(MenuPage previousPage)
{
    PageMotionPrepare(previousPage);
}

static void EnterLoop2Start()
{
    if (!PageMotionStart())
        return;
    switch (LogicLoop2GetState())
    {
        case loop2Waiting: MenuNotify("Balancing..."); break;
        case loop2Ready:
        case loop2Finished:
        case loop2Fault: MenuNotify(PageLoop2Error(LogicLoop2Get()->error)); break;
        case loop2AlignA:
        case loop2AlignB:
        case loop2AlignC:
        case loop2AlignD:
        case loop2SegAC:
        case loop2SegCB:
        case loop2SegBD:
        case loop2SegDA:
        case loop2Stopping: MenuNotify("Running"); break;
        default: MenuNotify("Start failed"); break;
    }
}

static void EnterLoop2Stop()
{
    PageMotionStop();
}

static void EnterLoop2Calibrate()
{
    PageMotionCalibrate();
}

static const char* PageLoop2Subtitle(uint8_t index)
{
    const LogicLoop2Data* data = LogicLoop2Get();

    if (index == 0U && data->state == loop2Ready)
        return "At A, face B";
    if (index == 0U && data->state != loop2Idle)
        return states[data->state];
    return subtitles[index];
}

static uint8_t PageLoop2CanLeave(MenuPage nextPage)
{
    return PageMotionCanLeave(nextPage, pageLoop2Status, pageLoop2Settings);
}
