#include "PageMonitor.h"
#include "Monitor.h"
#include <stddef.h>

static char lines[5][22];

static void PageMonitorReadStatus(MenuStatusData* data);

const MenuPageConfig pageMonitorConfig =
{
    .title = "PID Monitor",
    .readStatus = PageMonitorReadStatus
};

static void PageMonitorReadStatus(MenuStatusData* data)
{
    const MonitorData* snapshot = MonitorGet();
    uint8_t i;

    MenuFormatValue(lines[0], "Position Kp", snapshot->positionGains.kp, snapshot->isGainsValid);
    MenuFormatValue(lines[1], "Speed Kp", snapshot->speedGains.kp, snapshot->isGainsValid);
    MenuFormatValue(lines[2], "Speed Ki", snapshot->speedGains.ki, snapshot->isGainsValid);
    MenuFormatValue(lines[3], "Pitch Kp", snapshot->pitchGains.kp, snapshot->isGainsValid);
    MenuFormatValue(lines[4], "Pitch Kd", snapshot->pitchGains.kd, snapshot->isGainsValid);

    *data = (MenuStatusData){ .title = pageMonitorConfig.title, .buttons = { NULL, NULL, NULL, "BK" } };
    data->lines[0] = "Active PID gains";
    for (i = 0; i < 5; i++)
        data->lines[i + 1U] = lines[i];
}
