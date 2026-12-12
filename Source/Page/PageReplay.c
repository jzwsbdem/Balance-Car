#include "PageReplay.h"
#include "LogicReplay.h"
#include "Recorder.h"
#include "PageMotion.h"
#include "Car.h"
#include <stddef.h>
#include <stdio.h>

static char pointText[28];
static char lenText[22];
static char remText[22];
static char posText[22];
static const char* const states[] =
{
    "Stopped", "Recording...", "Balancing...", "Ready", "Replaying", "Stopping", "Finished", "Fault", "Turning"
};
static const char* const subtitles[] =
{
    "Push Car A to B",
    "At A, align heading",
    "Stop Replay",
    "View Path Status",
    "Adjust & Save"
};

static const char* PageReplaySubtitle(uint8_t index);
static void PageReplayReadStatus(MenuStatusData* status);
static uint8_t PageReplayCanLeave(MenuPage nextPage);
static void EnterReplayRecord();
static void EnterReplayStart();
static void EnterReplayStop();
static void EnterReplaySave();
static void EnterReplayClear();

static const MenuItem items[] =
{
    { "Record", pageCount, EnterReplayRecord },
    { "Start", pageCount, EnterReplayStart },
    { "Stop", pageCount, EnterReplayStop },
    { "Status", pageReplayStatus, NULL },
    { "Settings", pageReplaySettings, NULL }
};

static const MenuItem settingsItems[] =
{
    { "Global", pageGlobalSettings, NULL },
    { "Balance", pageBalanceSettings, NULL },
    { "Anchor", pageHoldSettings, NULL },
    { "Motion", pageReplayMotion, NULL },
    { "Path", pageReplayStorage, NULL }
};

static const MenuItem storageItems[] =
{
    { "Save", pageCount, EnterReplaySave },
    { "Clear", pageCount, EnterReplayClear }
};

const MenuPageConfig pageReplayConfig =
{
    .title = "Path Replay",
    .items = items,
    .count = 5,
    .subtitle = PageReplaySubtitle,
    .canLeave = PageReplayCanLeave
};

static const MenuItem statusItems[] =
{
    { "Replay Status", pageReplayDetails, NULL },
    { "Errors", pageReporter, NULL }
};

const MenuPageConfig pageReplayStatusConfig =
{
    .title = "Status",
    .items = statusItems,
    .count = sizeof(statusItems) / sizeof(statusItems[0])
};

const MenuPageConfig pageReplayDetailsConfig =
{
    .title = "Replay Status",
    .readStatus = PageReplayReadStatus
};

const MenuPageConfig pageReplaySettingsConfig =
{
    .title = "Settings",
    .items = settingsItems,
    .count = sizeof(settingsItems) / sizeof(settingsItems[0])
};

const MenuPageConfig pageReplayStorageConfig =
{
    .title = "Path",
    .items = storageItems,
    .count = sizeof(storageItems) / sizeof(storageItems[0])
};

static const char* PageReplayError(LogicReplayError error)
{
    return error == ERR_NONE ? NULL : ReporterGetInfo(reporterReplay, error)->reason;
}

static void PageReplayReadStatus(MenuStatusData* status)
{
    const LogicReplayData* data = LogicReplayGet();
    uint8_t isRunning = data->state == replayRunning || data->state == replayTurning || data->state == replayRecording;

    static const char* const paths[] = { "Empty", "Recording", "Ready", "Incomplete", "Full" };
    uint8_t isNearFull = data->state == replayRecording && data->pointCount >= RECORDER_WARN_POINTS;
    snprintf(pointText, sizeof(pointText), "%s %u/%u%s", isNearFull ? "Near full" : paths[data->pathState],
        (unsigned)data->pointCount, (unsigned)RECORDER_MAX_POINTS, data->isSavedInFlash ? " Flash" : "");
    MenuFormatValue(lenText, "Len m", data->totalDistance, data->pointCount > 0U);
    MenuFormatValue(remText, "Rem m", data->remainingDistance, data->state == replayRunning || data->state == replayTurning);
    if (data->isGoalValid)
        MenuFormatValue(remText, "Goal err m", data->goalError, 1);
    snprintf(posText, sizeof(posText), "X:%.2f Y:%.2f", (double)data->posX, (double)data->posY);

    *status = (MenuStatusData){ .title = pageReplayDetailsConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    status->lines[0] = states[data->state];
    status->lines[1] = pointText;
    status->lines[2] = lenText;
    status->lines[3] = remText;
    status->lines[4] = isRunning ? posText : PageReplayError(data->error);
    status->lines[5] = isNearFull ? "Press OK to finish" : (isRunning ? PageReplayError(data->error) : NULL);
    if (data->state == replayReady)
        status->lines[5] = "Confirm A & heading";
}

static void EnterReplayRecord()
{
    uint8_t wasRecording = LogicReplayGetState() == replayRecording;

    if (CarRecordToggle() != carOk)
    {
        const char* error = PageReplayError(LogicReplayGet()->error);
        MenuNotify(error ? error : (wasRecording ? "Path too short" : "Stop before record"));
        return;
    }
    MenuNotify(wasRecording ? "Record done" : "Push car to B...");
}

static void EnterReplayStart()
{
    if (!PageMotionStart())
    {
        if (LogicReplayGetState() == replayFinished || LogicReplayGetState() == replayFault)
            MenuNotify("Stop, return to A");
        return;
    }
    switch (LogicReplayGetState())
    {
        case replayWaiting: MenuNotify("Balancing..."); break;
        case replayReady: MenuNotify("Aligned? OK to run"); break;
        case replayFinished:
        case replayFault: MenuNotify("Stop, return to A"); break;
        case replayRunning:
        case replayTurning:
        case replayStopping: MenuNotify("Replaying..."); break;
        default: MenuNotify(PageReplayError(LogicReplayGet()->error) ? PageReplayError(LogicReplayGet()->error) : "Start failed"); break;
    }
}

static void EnterReplayStop()
{
    PageMotionStop();
}

static void EnterReplaySave()
{
    if (LogicReplaySavePath())
        MenuPopup("Path saved", "Stored in Flash", 1500);
    else
        MenuPopup("Save failed", PageReplayError(LogicReplayGet()->error) ? PageReplayError(LogicReplayGet()->error) : "Stop & record first", 1500);
}

static void EnterReplayClear()
{
    if (LogicReplayClearPath())
        MenuPopup("Path cleared", "Flash erased", 1500);
    else
        MenuPopup("Clear failed", PageReplayError(LogicReplayGet()->error) ? PageReplayError(LogicReplayGet()->error) : "Stop before clear", 1500);
}

static const char* PageReplaySubtitle(uint8_t index)
{
    const LogicReplayData* data = LogicReplayGet();

    if (index == 0U)
    {
        if (data->state == replayRecording)
        {
            if (data->pointCount >= RECORDER_WARN_POINTS)
                return "Near full! OK to end";
            snprintf(pointText, sizeof(pointText), "Points %u/%u", (unsigned)data->pointCount, (unsigned)RECORDER_MAX_POINTS);
            return pointText;
        }
        if (data->pathState == replayPathIncomplete || data->pathState == replayPathCapacity)
            return PageReplayError(data->error);
    }
    if (index == 1U && data->state != replayIdle)
    {
        if (data->state == replayReady)
            return "Aligned? OK to run";
        if (data->state == replayFinished || data->state == replayFault)
            return "Stop, return to A";
        return states[data->state];
    }
    return subtitles[index];
}

static uint8_t PageReplayCanLeave(MenuPage nextPage)
{
    return PageMotionCanLeave(nextPage, pageReplayStatus, pageReplaySettings);
}
