#include "MenuConfig.h"
#include "PageSelection.h"
#include "PageHold.h"
#include "PageLoop1.h"
#include "PageLoop2.h"
#include "PageReplay.h"
#include "PageRemote.h"
#include "PageSettings.h"
#include "PageMonitor.h"
#include "PageReporter.h"
#include <stddef.h>

static const MenuPageConfig* const pages[pageCount] =
{
    [pageLoop1Details] = &pageLoop1DetailsConfig,
    [pageLoop2Details] = &pageLoop2DetailsConfig,
    [pageReplayDetails] = &pageReplayDetailsConfig,
    [pageRemoteDetails] = &pageRemoteDetailsConfig,
    [pageReporter] = &pageReporterConfig,
    [pageReporterDetails] = &pageReporterDetailsConfig,
    [pageReporterSnapshot] = &pageReporterSnapshotConfig,
    [pageGlobalParameters] = &pageSettingsGlobalParametersConfig,
    [pageFilters] = &pageSettingsFiltersConfig,
    [pageComplementary] = &pageSettingsComplementaryConfig,
    [pageLowPass] = &pageSettingsLowPassConfig,
    [pageKalman] = &pageSettingsKalmanConfig,
    [pageMahony] = &pageSettingsMahonyConfig,
    [pageReference] = &pageSettingsReferenceConfig,
    [pageVehicle] = &pageSettingsVehicleConfig,
    [pageSelection] = &pageSelectionConfig,
    [pageHold] = &pageHoldConfig,
    [pageLoop1] = &pageLoop1Config,
    [pageLoop2] = &pageLoop2Config,
    [pageReplay] = &pageReplayConfig,
    [pageRemote] = &pageRemoteConfig,
    [pageStatus] = &pageHoldStatusMenuConfig,
    [pageSettings] = &pageSettingsConfig,
    [pagePositionPID] = &pageSettingsPositionConfig,
    [pageGlobalSettings] = &pageSettingsGlobalConfig,
    [pageSpeedPID] = &pageSettingsSpeedConfig,
    [pagePitchPID] = &pageSettingsPitchConfig,
    [pageLoop1Settings] = &pageSettingsLoop1Config,
    [pageLoop1Route] = &pageSettingsRouteConfig,
    [pageLoop1Status] = &pageLoop1StatusConfig,
    [pageLoop1Motion] = &pageSettingsMotionConfig,
    [pageLoop2Settings] = &pageSettingsLoop2Config,
    [pageLoop2Route] = &pageSettingsLoop2RouteConfig,
    [pageLoop1Parking] = &pageSettingsLoop1ParkingConfig,
    [pageLoop2Parking] = &pageSettingsLoop2ParkingConfig,
    [pageSpeedFeedForward] = &pageSettingsSpeedFeedForwardConfig,
    [pageLoop2Ramp] = &pageSettingsLoop2RampConfig,
    [pagePIDSettings] = &pageSettingsPIDConfig,
    [pageSteeringSettings] = &pageSettingsSteeringConfig,
    [pageYawRateFeedForward] = &pageSettingsYawRateFeedForwardConfig,
    [pageLoop1Track] = &pageSettingsLoop1TrackConfig,
    [pageLoop2Status] = &pageLoop2StatusConfig,
    [pageLoop2Motion] = &pageSettingsLoop2MotionConfig,
    [pageReplaySettings] = &pageReplaySettingsConfig,
    [pageReplayStorage] = &pageReplayStorageConfig,
    [pageReplayStatus] = &pageReplayStatusConfig,
    [pageReplayMotion] = &pageSettingsReplayMotionConfig,
    [pageReplayParams] = &pageSettingsReplayConfig,
    [pageRemoteSettings] = &pageSettingsRemoteMenuConfig,
    [pageRemoteStatus] = &pageRemoteStatusConfig,
    [pageRemoteMotion] = &pageSettingsRemoteMotionConfig,
    [pageRemoteParams] = &pageSettingsRemoteConfig,
    [pageYawPID] = &pageSettingsYawConfig,
    [pageYawRatePID] = &pageSettingsYawRateConfig,
    [pageLineFollowPID] = &pageSettingsLineConfig,
    [pagePIDMonitor] = &pageMonitorConfig,
    [pageBalanceSettings] = &pageSettingsBalanceConfig,
    [pageHoldSettings] = &pageSettingsHoldConfig,
    [pageHoldStatus] = &pageHoldStatusConfig,
};

const MenuPageConfig* MenuConfigGet(MenuPage page)
{
    return page < pageCount ? pages[page] : NULL;
}
