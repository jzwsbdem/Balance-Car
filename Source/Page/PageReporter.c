#include "PageReporter.h"
#include "Reporter.h"
#include "MathUtil.h"
#include <stdio.h>
#include <string.h>

static char lines[6][22];
static void PageReporterDetails(MenuStatusData* status);
static void PageReporterSnapshot(MenuStatusData* status);
static void PageReporterClear();

static const MenuItem items[] =
{
    { "Details", pageReporterDetails, NULL },
    { "Snapshot", pageReporterSnapshot, NULL },
    { "Clear", pageCount, PageReporterClear }
};

const MenuPageConfig pageReporterConfig =
{
    .title = "Errors",
    .items = items,
    .count = sizeof(items) / sizeof(items[0])
};
const MenuPageConfig pageReporterDetailsConfig = { .title = "Error Details", .readStatus = PageReporterDetails };
const MenuPageConfig pageReporterSnapshotConfig = { .title = "Snapshot", .readStatus = PageReporterSnapshot };

static void PageReporterDetails(MenuStatusData* status)
{
    ReporterData report;
    ReporterGet(&report);
    const ReporterInfo* info = ReporterGetInfo(report.source, report.code);
    *status = (MenuStatusData){ .title = "Error Details", .buttons = { NULL, NULL, NULL, "BK" } };
    if (!report.hasError)
    {
        status->lines[0] = "No error recorded";
        return;
    }
    const char* split = strchr(info->name, '_');
    split = split ? strchr(split + 1, '_') : NULL;
    snprintf(lines[0], sizeof(lines[0]), "%.*s", split ? (int)(split - info->name) : 21, info->name);
    snprintf(lines[1], sizeof(lines[1]), "%.21s", split ? split + 1 : "");
    snprintf(lines[2], sizeof(lines[2]), "M%u %lu ms", (unsigned)report.mode, (unsigned long)report.tick);
    status->lines[0] = lines[0];
    status->lines[1] = lines[1];
    status->lines[2] = lines[2];
    status->lines[3] = info->reason;
    status->lines[4] = info->action;
    status->lines[5] = "RAM record";
}

static void PageReporterSnapshot(MenuStatusData* status)
{
    ReporterData report;
    ReporterGet(&report);
    *status = (MenuStatusData){ .title = "Snapshot", .buttons = { NULL, NULL, NULL, "BK" } };
    if (!report.hasError || !report.hasSnapshot)
    {
        status->lines[0] = "No snapshot";
        return;
    }
    if (report.snapshot.type == reporterSnapshotControl)
    {
        const ReporterControlData* data = &report.snapshot.data.control;
        snprintf(lines[0], sizeof(lines[0]), "P:%.1f R:%.1f deg", (double)MATH_RAD2DEG(data->pitch), (double)MATH_RAD2DEG(data->roll));
        snprintf(lines[1], sizeof(lines[1]), "V:%.2f T:%.2f m/s", (double)data->speed, (double)data->targetSpeed);
        snprintf(lines[2], sizeof(lines[2]), "L:%.1f R:%.1f %%", (double)data->leftDuty, (double)data->rightDuty);
        snprintf(lines[3], sizeof(lines[3]), "IMU age %lu ms", (unsigned long)data->attitudeAgeMs);
        snprintf(lines[4], sizeof(lines[4]), "Out age %lu ms", (unsigned long)data->outputAgeMs);
        snprintf(lines[5], sizeof(lines[5]), "%s F:%u", data->isDataValid ? "Last known" : "Data invalid", (unsigned)data->motorFlags);
    }
    else if (report.snapshot.type == reporterSnapshotSystem)
    {
        static const char* const objects[] = { "Unknown", "Motion timer", "Estimator", "Menu", "Console", "Balance", "Hold", "Loop1", "Loop2", "Replay", "Remote", "Left motor", "Right motor", "Left encoder", "Right encoder", "IMU", "Watchdog" };
        status->lines[0] = "Initialization";
        status->lines[1] = report.snapshot.detail < sizeof(objects) / sizeof(objects[0]) ? objects[report.snapshot.detail] : "Unknown module";
        return;
    }
    else
    {
        const ReporterMotionData* data = &report.snapshot.data.motion;
        snprintf(lines[0], sizeof(lines[0]), "State %u", (unsigned)report.snapshot.state);
        snprintf(lines[1], sizeof(lines[1]), "X:%.2f Y:%.2f", (double)data->x, (double)data->y);
        MenuFormatValue(lines[2], "Dist m", data->distance, 1);
        MenuFormatValue(lines[3], "Error m", data->error, 1);
        MenuFormatValue(lines[4], "Angle deg", MATH_RAD2DEG(data->angle), 1);
        snprintf(lines[5], sizeof(lines[5]), "Points %u", (unsigned)data->pointCount);
    }
    for (uint8_t i = 0; i < 6U; i++)
        status->lines[i] = lines[i];
    if (report.snapshot.type == reporterSnapshotMotion)
    {
        ReporterSource source = (ReporterSource)report.snapshot.detail;
        if (source != reporterLoop2 && source != reporterReplay)
            status->lines[1] = NULL;
        uint8_t hasErrorValue = (report.source == reporterLoop1 && report.code == ERR_L1_GOAL) ||
            (report.source == reporterLoop2 && report.code == ERR_L2_GOAL) ||
            (report.source == reporterReplay && (report.code == ERR_RPL_GOAL || report.code == ERR_RPL_OFF_PATH));
        if (!hasErrorValue)
            status->lines[3] = NULL;
        if (source != reporterReplay)
            status->lines[5] = NULL;
    }
}

static void PageReporterClear()
{
    ReporterClear();
    MenuNotify("Error record cleared");
}
