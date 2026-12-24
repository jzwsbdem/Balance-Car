#pragma once
#include <stdint.h>

#define MENU_HISTORY_COUNT 8U

typedef enum
{
    pageSelection = 0,
    pageHold,
    pageLoop1,
    pageLoop2,
    pageReplay,
    pageRemote,
    pageStatus,
    pageSettings,
    pagePositionPID,
    pageGlobalSettings,
    pageSpeedPID,
    pagePitchPID,
    pageLoop1Settings,
    pageLoop1Route,
    pageLoop1Status,
    pageLoop1Motion,
    pageLoop2Settings,
    pageLoop2Route,
    pageLoop2Status,
    pageLoop2Motion,
    pageReplaySettings,
    pageReplayStatus,
    pageReplayMotion,
    pageReplayParams,
    pageRemoteSettings,
    pageRemoteStatus,
    pageRemoteMotion,
    pageRemoteParams,
    pageYawPID,
    pageYawRatePID,
    pageLineFollowPID,
    pagePIDMonitor,
    pageBalanceSettings,
    pageHoldSettings,
    pageHoldStatus,
    pageReplayStorage,
    pageLoop1Details,
    pageLoop2Details,
    pageReplayDetails,
    pageRemoteDetails,
    pageReporter,
    pageReporterDetails,
    pageReporterSnapshot,
    pageGlobalParameters,
    pageVehicle,
    pageFilters,
    pageComplementary,
    pageLowPass,
    pageKalman,
    pageMahony,
    pageReference,
    pageLoop1Parking,
    pageLoop2Parking,
    pageSpeedFeedForward,
    pageLoop2Ramp,
    pagePIDSettings,
    pageSteeringSettings,
    pageYawRateFeedForward,
    pageLoop1Track,
    pageCount
}
MenuPage;

typedef enum
{
    menuKeyNone = 0,
    menuKeyConfirm,
    menuKeyBack,
    menuKeyUp,
    menuKeyDown
}
MenuKey;

uint8_t MenuInit();
void MenuTask();
MenuPage MenuGetPage();
uint8_t MenuIsDisplayReady();
uint8_t MenuReadNavigation(uint8_t* data);
MenuPage MenuGetModePage();
void MenuSwitchPage(MenuPage nextPage);
void MenuRequestRedraw();

void MenuNotify(const char* text);

void MenuPopup(const char* line1, const char* line2, uint32_t displayTime);
