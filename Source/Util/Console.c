#include "Console.h"
#include "Board.h"
#include "Estimator.h"
#include "Balance.h"
#include "Car.h"
#include "Watchdog.h"
#include "LogicLoop1.h"
#include "LogicLoop2.h"
#include "LogicReplay.h"
#include "LogicRemote.h"
#include "MenuCore.h"
#include "MenuView.h"
#include "Indicator.h"
#include "LogicHold.h"
#include "EditorConfig.h"
#include "Calibrator.h"
#include "Persister.h"
#include "Telemetry.h"
#include "Reporter.h"
#include "Scheduler.h"
#include "Timer.h"
#include <string.h>

#define CONSOLE_PERIOD_MS 5U
#define CONSOLE_TELEMETRY_PERIOD_MS 20U
#define CONSOLE_BLUETOOTH_TELEMETRY_MS 200U
#define CONSOLE_BLUETOOTH_FILTER_MS 750U
#define CONSOLE_BLUETOOTH_TIMEOUT_MS 3500U
#define CONSOLE_BLUETOOTH_FRAME_GAP_MS 120U
#define CONSOLE_GREYSCALE_PERIOD_MS 50U
#define CONSOLE_HW_PERIOD_MS 500U
#define CONSOLE_MAX_RX_BYTES 32U
#define CONSOLE_RESULT_RETRY_MS 200U
#define CONSOLE_REPLY_COUNT 8U
#define CONSOLE_HEADER_0 0xAAU
#define CONSOLE_HEADER_1 0x55U

#define CONSOLE_FRAME_OLED_PAGE 0x01U
#define CONSOLE_FRAME_TELEMETRY 0x02U
#define CONSOLE_FRAME_HARDWARE 0x03U
#define CONSOLE_FRAME_PID_V2 0x07U
#define CONSOLE_FRAME_SAVE_RESULT 0x08U
#define CONSOLE_FRAME_RESULT 0x09U
#define CONSOLE_FRAME_FILTER 0x0AU
#define CONSOLE_FRAME_FILTER_EXTRA 0x0BU
#define CONSOLE_FRAME_GOAL 0x0CU
#define CONSOLE_FRAME_REPORTER 0x0DU
#define CONSOLE_FRAME_MENU 0x0EU
#define CONSOLE_FRAME_OLED_CHECK 0x0FU
#define CONSOLE_PROTOCOL_VERSION 1U
#define CONSOLE_TELEMETRY_EXT_SIZE 81U
#define CONSOLE_FRAME_GREYSCALE 0x05U
#define CONSOLE_FRAME_TASKS 0x06U
#define CONSOLE_FRAME_KEY 0x10U
#define CONSOLE_FRAME_SYNC 0x11U
#define CONSOLE_SYNC_PITCH_SOURCE 0x01U
#define CONSOLE_SYNC_REMOTE_RAMP 0x02U
#define CONSOLE_SYNC_YAW_RATE_EXTRA 0x04U
#define CONSOLE_SYNC_TURN_LEAD 0x08U
#define CONSOLE_SYNC_GOAL_DECEL 0x10U
#define CONSOLE_SYNC_SPEED_FF 0x20U
#define CONSOLE_SYNC_LOOP2_MOTION 0x40U
#define CONSOLE_FRAME_PID_SET_V2 0x14U
#define CONSOLE_FRAME_CMD 0x13U
#define CONSOLE_FRAME_REMOTE 0x15U
#define CONSOLE_FRAME_KEEPALIVE 0x16U
#define CONSOLE_FRAME_MENU_REQUEST 0x17U
#define CONSOLE_MENU_ALIGN 0x01U

#define CONSOLE_CMD_START 0x01U
#define CONSOLE_CMD_STOP 0x02U
#define CONSOLE_CMD_CALIBRATE 0x03U
#define CONSOLE_CMD_READ_PID 0x04U
#define CONSOLE_CMD_SAVE_PARAMS 0x05U
#define CONSOLE_CMD_RECORD 0x06U
#define CONSOLE_CMD_SAVE_PATH 0x07U
#define CONSOLE_CMD_CLEAR_PATH 0x08U
#define CONSOLE_CMD_CLEAR_ERRORS 0x09U
#define CONSOLE_CMD_START_MODE_BASE 0x20U

#define CONSOLE_RX_MAX_PAYLOAD 8U
#define CONSOLE_OLED_FRAME_SIZE (5U + OLED_WIDTH + 1U)
#define CONSOLE_MENU_FRAME_SIZE (10U + OLED_PAGES * (1U + MENU_DISPLAY_COLUMNS) + 2U * MENU_HISTORY_COUNT)

typedef enum
{
    consoleRxHeader0 = 0,
    consoleRxHeader1,
    consoleRxType,
    consoleRxLength,
    consoleRxPayload,
    consoleRxChecksum,
    consoleRxDiscard
}
ConsoleRxState;

static Serial* consoleSerial;
static Serial* debugPort;
static uint32_t bluetoothLastFrameTick;
static const OLED* consoleDisplay;
static Key* const consoleKeys[4] = { &key1, &key2, &key3, &key4 };

static uint8_t previousBuffer[OLED_PAGES][OLED_WIDTH];
static uint8_t currentBuffer[OLED_PAGES][OLED_WIDTH];
static uint8_t txFrame[CONSOLE_OLED_FRAME_SIZE];
static uint8_t dirtyMask;
static uint8_t nextPage;
static uint8_t isHardwareDirty;
static uint8_t isPidDirty;
typedef struct
{
    Serial* port;
    uint32_t tick;
    uint8_t length;
    uint8_t frame[13];
}
ConsoleReply;

static ConsoleReply replies[CONSOLE_REPLY_COUNT];
static uint8_t replyHead;
static uint8_t replyTail;
static uint8_t replyCount;
static uint8_t isExtended;
static uint8_t syncFeatures;
static uint32_t telemetrySeq;
static uint32_t telemetryScheduleTick;
static uint8_t isGreyscaleDirty;
static uint8_t isTasksDirty;
static uint32_t hardwareTick;
static uint32_t pidTick;
static uint32_t pidRevision;
static uint32_t telemetryTick;
static uint32_t filterTick;
static uint32_t reporterTick;
static uint32_t greyscaleTick;
static uint32_t tasksTick;
static uint8_t menuRequest;
static uint8_t isMenuAlignRequested;
static uint8_t isInitialized;

typedef struct
{
    ConsoleRxState state;
    uint8_t type;
    uint8_t length;
    uint8_t index;
    uint8_t checksum;
    uint8_t payload[CONSOLE_RX_MAX_PAYLOAD];
    uint32_t tick;
    uint32_t lastByteTick;
    uint32_t overflowCount;
    uint32_t errorCount;
}
ConsoleRxParser;

static ConsoleRxParser consoleRx;
static ConsoleRxParser bluetoothRx;

typedef enum
{
    consoleOk,
    consoleInvalid,
    consoleBusy,
    consoleNoMode,
    consoleUnavailable,
    consoleSaveFailed,
    consoleNoPath
}
ConsoleResult;

static ConsoleResult ConsoleCarResult(CarResult result)
{
    switch (result)
    {
        case carOk: return consoleOk;
        case carNoMode: return consoleNoMode;
        case carBusy: return consoleBusy;
        case carNoPath: return consoleNoPath;
        default: return consoleUnavailable;
    }
}

static ConsoleResult ConsoleRunCommand(uint8_t command)
{
    if (command > CONSOLE_CMD_START_MODE_BASE && command <= CONSOLE_CMD_START_MODE_BASE + carRemote)
    {
        CarResult result = CarSelectMode((CarMode)(command - CONSOLE_CMD_START_MODE_BASE));
        return ConsoleCarResult(result == carOk ? CarStart() : result);
    }
    switch (command)
    {
        case CONSOLE_CMD_START:
            return ConsoleCarResult(CarStart());
        case CONSOLE_CMD_STOP:
            return ConsoleCarResult(CarStop());
        case CONSOLE_CMD_CALIBRATE:
            return ConsoleCarResult(CarCalibrate());
        case CONSOLE_CMD_RECORD:
        {
            CarResult result = CarSelectMode(carReplay);
            return ConsoleCarResult(result == carOk ? CarRecordToggle() : result);
        }
        case CONSOLE_CMD_SAVE_PATH:
            return LogicReplaySavePath() ? consoleOk : consoleUnavailable;
        case CONSOLE_CMD_CLEAR_PATH:
            return LogicReplayClearPath() ? consoleOk : consoleUnavailable;
        case CONSOLE_CMD_CLEAR_ERRORS:
            ReporterClear();
            return consoleOk;
        case CONSOLE_CMD_READ_PID:
            isPidDirty = 1;
            return consoleOk;
        case CONSOLE_CMD_SAVE_PARAMS:
            if (CarIsBusy())
                return consoleBusy;
            return PersisterSave() ? consoleOk : consoleSaveFailed;
        default:
            return consoleInvalid;
    }
}

static void ConsoleQueueReply(const uint8_t* frame, uint8_t length)
{
    if (replyCount >= CONSOLE_REPLY_COUNT)
        return;

    ConsoleReply* reply = &replies[replyHead];
    reply->port = consoleSerial;
    reply->tick = TimerGetTick();
    reply->length = length;
    memcpy(reply->frame, frame, length);
    replyHead = (replyHead + 1U) % CONSOLE_REPLY_COUNT;
    replyCount++;
}

static void ConsoleQueueResult(uint8_t type, const uint8_t* request, ConsoleResult result, float effectiveValue)
{
    uint8_t check = 0;
    uint8_t frame[13] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_RESULT, 8U,
                         request[0], request[1], type, (uint8_t)result };
    memcpy(&frame[8], &effectiveValue, sizeof(effectiveValue));
    for (uint8_t i = 2; i < sizeof(frame) - 1U; i++)
        check ^= frame[i];
    frame[sizeof(frame) - 1U] = check;
    ConsoleQueueReply(frame, sizeof(frame));
}

static void ConsoleSendReply()
{
    if (!replyCount)
        return;

    const ConsoleReply* reply = &replies[replyTail];
    if (SerialSendArray(reply->port, reply->frame, reply->length) != reply->length &&
        TimerGetTick() - reply->tick < CONSOLE_RESULT_RETRY_MS)
        return;
    replyTail = (replyTail + 1U) % CONSOLE_REPLY_COUNT;
    replyCount--;
}

static void ConsoleHandleFrame(uint8_t type, const uint8_t* payload, uint8_t length, uint32_t tick)
{
    uint8_t needsReply = (type == CONSOLE_FRAME_PID_SET_V2 && length == 8U && isExtended) ||
        (type == CONSOLE_FRAME_CMD && ((length == 3U && isExtended) ||
        (length == 1U && payload[0] == CONSOLE_CMD_SAVE_PARAMS)));


    if (replyCount >= CONSOLE_REPLY_COUNT && needsReply &&
        !(type == CONSOLE_FRAME_CMD && length && payload[0] == CONSOLE_CMD_STOP))
        return;

    if (type == CONSOLE_FRAME_KEY && length == 1U)
    {
        uint8_t key = payload[0];
        if (key >= 1U && key <= 4U)
            KeyTrigger(consoleKeys[key - 1U]);
    }
    else if (type == CONSOLE_FRAME_SYNC && length <= 2U)
    {
        isExtended = length && payload[0] == CONSOLE_PROTOCOL_VERSION;
        syncFeatures = isExtended && length == 2U ? payload[1] : 0U;
        ConsoleRequestSync();
    }
    else if (type == CONSOLE_FRAME_MENU_REQUEST &&
        (length == 1U || (length == 2U && payload[1] == CONSOLE_MENU_ALIGN)))
    {
        menuRequest = payload[0];
        isMenuAlignRequested = length == 2U;
    }
    else if (type == CONSOLE_FRAME_PID_SET_V2 && (length == 6U || (length == 8U && isExtended)))
    {
        const ParameterGroup* group = EditorConfigGet((ParameterGroupId)payload[0]);
        float value, effective = 0.0f;
        memcpy(&value, &payload[2], sizeof(value));
        uint32_t revision = EditorGetRevision();
        ConsoleResult result = EditorWrite(group, payload[1], value) ? consoleOk : consoleInvalid;
        if (result == consoleOk)
        {
            MenuRequestRedraw();
            if (payload[0] == parameterVehicle && EditorGetRevision() != revision)
                MenuPopup("Vehicle updated", "Rerecord old path", 2000);
        }
        if (length == 8U)
        {
            EditorRead(group, payload[1], &effective);
            ConsoleQueueResult(type, &payload[6], result, effective);
        }
        isPidDirty = 1;
    }
    else if (type == CONSOLE_FRAME_REMOTE && length == 3U)
        LogicRemoteSetTimedInput((float)(int8_t)payload[0] * 0.01f, (float)(int8_t)payload[1] * 0.01f, payload[2] != 0U, tick);
    else if (type == CONSOLE_FRAME_CMD && (length == 1U || (length == 3U && isExtended)))
    {
        ConsoleResult result = ConsoleRunCommand(payload[0]);
        if (length == 3U)
            ConsoleQueueResult(type, &payload[1], result, 0.0f);
        else if (payload[0] == CONSOLE_CMD_SAVE_PARAMS)
        {
            uint8_t saved = result == consoleOk ? 1U : 2U;
            uint8_t frame[] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_SAVE_RESULT,
                                1U, saved, CONSOLE_FRAME_SAVE_RESULT ^ 1U ^ saved };
            ConsoleQueueReply(frame, sizeof(frame));
        }
    }
}

static void ConsoleRouteFrame(Serial* port, const ConsoleRxParser* parser)
{
    uint8_t isSync = parser->type == CONSOLE_FRAME_SYNC && (parser->length == 1U || parser->length == 2U) &&
        parser->payload[0] == CONSOLE_PROTOCOL_VERSION;

    if (port != consoleSerial)
    {
        if (!isSync || port != bluetooth.serial)
            return;
        consoleSerial = port;
        menuRequest = 0;
        telemetryTick = TimerGetTick();
        telemetryScheduleTick = telemetryTick;
        BluetoothReset(&bluetooth);
    }
    if (parser->type == CONSOLE_FRAME_KEEPALIVE && parser->length != 0U)
        return;
    if (port == bluetooth.serial)
        bluetoothLastFrameTick = TimerGetTick();
    if (parser->type == CONSOLE_FRAME_KEEPALIVE)
        return;
    ConsoleHandleFrame(parser->type, parser->payload, parser->length, parser->tick);
}

static void ConsoleProcessByte(Serial* port, ConsoleRxParser* parser, uint8_t byte, uint32_t tick)
{
    switch (parser->state)
    {
        case consoleRxHeader0:
            if (byte == CONSOLE_HEADER_0)
            {
                parser->tick = tick;
                parser->state = consoleRxHeader1;
            }
            break;

        case consoleRxHeader1:
            if (byte == CONSOLE_HEADER_1)
                parser->state = consoleRxType;
            else if (byte != CONSOLE_HEADER_0)
                parser->state = consoleRxHeader0;
            else
                parser->tick = tick;
            break;

        case consoleRxType:
            parser->type = byte;
            parser->checksum = byte;
            parser->state = consoleRxLength;
            break;

        case consoleRxLength:
            parser->length = byte;
            parser->checksum ^= byte;
            parser->index = 0;
            if (parser->length > CONSOLE_RX_MAX_PAYLOAD)
                parser->state = port == bluetooth.serial ? consoleRxDiscard : consoleRxHeader0;
            else
                parser->state = parser->length ? consoleRxPayload : consoleRxChecksum;
            break;

        case consoleRxPayload:
            parser->payload[parser->index++] = byte;
            parser->checksum ^= byte;
            if (parser->index >= parser->length)
                parser->state = consoleRxChecksum;
            break;

        case consoleRxChecksum:
            if (byte == parser->checksum)
                ConsoleRouteFrame(port, parser);
            else
                LogicRemoteResetInput(port == consoleSerial ? remoteSourceWeb : remoteSourceBluetooth);
            parser->state = consoleRxHeader0;
            break;

        case consoleRxDiscard:
            if (parser->index++ == parser->length)
                parser->state = consoleRxHeader0;
            break;

        default:
            parser->state = consoleRxHeader0;
            break;
    }
}

static void ConsolePollRx(Serial* port, ConsoleRxParser* parser)
{
    uint8_t byte;
    uint8_t rxCount = 0;
    uint32_t tick;

    if (parser->overflowCount != port->rxOverflowCount || parser->errorCount != port->errorCount)
    {
        parser->overflowCount = port->rxOverflowCount;
        parser->errorCount = port->errorCount;
        parser->state = consoleRxHeader0;
        SerialDiscardRx(port);
        LogicRemoteResetInput(port == consoleSerial ? remoteSourceWeb : remoteSourceBluetooth);
        if (port == bluetooth.serial)
            BluetoothReset(&bluetooth);
        return;
    }

    while (rxCount < CONSOLE_MAX_RX_BYTES && SerialReadTimedByte(port, &byte, &tick))
    {
        if (tick - parser->lastByteTick >= CONSOLE_BLUETOOTH_FRAME_GAP_MS)
        {
            parser->state = consoleRxHeader0;
            if (port == bluetooth.serial)
                BluetoothReset(&bluetooth);
        }
        parser->lastByteTick = tick;
        if (port == bluetooth.serial && port != consoleSerial &&
            parser->state == consoleRxHeader0 && byte != CONSOLE_HEADER_0 && LogicRemoteGet()->isActive)
            BluetoothFeedTimedByte(&bluetooth, byte, tick);
        ConsoleProcessByte(port, parser, byte, tick);
        rxCount++;
    }
}

static void ConsoleSendDirtyPage()
{
    for (uint8_t offset = 0; offset < OLED_PAGES; offset++)
    {
        uint8_t page = (uint8_t)((nextPage + offset) % OLED_PAGES);
        if (!(dirtyMask & (uint8_t)(1U << page)))
            continue;

        txFrame[0] = CONSOLE_HEADER_0;
        txFrame[1] = CONSOLE_HEADER_1;
        txFrame[2] = CONSOLE_FRAME_OLED_PAGE;
        txFrame[3] = (uint8_t)(OLED_WIDTH + 1U);
        txFrame[4] = page;
        memcpy(&txFrame[5], currentBuffer[page], OLED_WIDTH);

        uint8_t checksum = (uint8_t)(txFrame[2] ^ txFrame[3] ^ txFrame[4]);
        for (uint16_t i = 0; i < OLED_WIDTH; i++)
            checksum ^= currentBuffer[page][i];
        txFrame[5U + OLED_WIDTH] = checksum;

        if (SerialSendArray(consoleSerial, txFrame, sizeof(txFrame)) == sizeof(txFrame))
        {
            memcpy(previousBuffer[page], currentBuffer[page], OLED_WIDTH);
            dirtyMask &= (uint8_t)~(1U << page);
            nextPage = (uint8_t)((page + 1U) % OLED_PAGES);
        }
        return;
    }
}

static uint8_t ConsoleSendCheckedFrame(uint8_t* frame, uint8_t end)
{
    uint8_t i;
    frame[3] = end - 4U;
    frame[end] = 0;
    for (i = 2; i < end; i++)
        frame[end] ^= frame[i];
    return SerialSendArray(consoleSerial, frame, end + 1U) == end + 1U;
}

static void ConsoleSendMenu()
{
    const MenuDisplay* display;
    uint8_t frame[CONSOLE_MENU_FRAME_SIZE] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_MENU };
    uint8_t end = 8;
    uint8_t row;
    uint8_t length;

    if (!menuRequest || !MenuIsDisplayReady())
        return;

    display = MenuViewGetDisplay();
    frame[4] = menuRequest;
    frame[5] = (uint8_t)MenuGetPage();
    frame[6] = (uint8_t)display->kind;
    frame[7] = display->selected;
    for (row = 0; row < OLED_PAGES; row++)
    {
        length = (uint8_t)strlen(display->lines[row]);
        frame[end++] = length;
        memcpy(&frame[end], display->lines[row], length);
        end += length;
    }
    if (isMenuAlignRequested)
        end += MenuReadNavigation(&frame[end]);
    if (ConsoleSendCheckedFrame(frame, end))
        menuRequest = 0;
}

static void ConsoleSendOLEDCheck()
{
    uint8_t frame[6U + OLED_PAGES * sizeof(uint32_t)] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_OLED_CHECK };
    uint8_t page;
    uint8_t column;
    uint32_t hash;

    frame[4] = menuRequest;
    for (page = 0; page < OLED_PAGES; page++)
    {
        hash = 2166136261UL;
        for (column = 0; column < OLED_WIDTH; column++)
            hash = (hash ^ previousBuffer[page][column]) * 16777619UL;
        memcpy(&frame[5U + page * sizeof(hash)], &hash, sizeof(hash));
    }
    if (ConsoleSendCheckedFrame(frame, sizeof(frame) - 1U))
        menuRequest = 0;
}

static void ConsoleSendHardwareStatus()
{
    const BoardHardwareStatus* status = BoardGetHardwareStatus();
    uint16_t mask = 0;
    uint8_t frame[14];

    if (status->oledFlag)
        mask |= (uint16_t)(1U << 0);
    if (status->mpu6050Flag)
        mask |= (uint16_t)(1U << 1);
    if (status->motorLeftFlag)
        mask |= (uint16_t)(1U << 2);
    if (status->motorRightFlag)
        mask |= (uint16_t)(1U << 3);
    if (status->encoderLeftFlag)
        mask |= (uint16_t)(1U << 4);
    if (status->encoderRightFlag)
        mask |= (uint16_t)(1U << 5);
    if (status->key1Flag)
        mask |= (uint16_t)(1U << 6);
    if (status->key2Flag)
        mask |= (uint16_t)(1U << 7);
    if (status->key3Flag)
        mask |= (uint16_t)(1U << 8);
    if (status->key4Flag)
        mask |= (uint16_t)(1U << 9);
    if (status->greyscaleFlag)
        mask |= (uint16_t)(1U << 10);

    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_HARDWARE;
    frame[3] = 9U;
    frame[4] = (uint8_t)(mask & 0xFFU);
    frame[5] = (uint8_t)((mask >> 8) & 0xFFU);
    frame[6] = mpu6050.diag;
    frame[7] = mpu6050.whoAmI;
    frame[8] = greyscale.initLines;
    frame[9] = greyscale.pingStage;
    frame[10] = greyscale.pingReply;
    frame[11] = greyscale.versionStage;
    frame[12] = greyscale.version;
    frame[13] = 0;
    for (uint8_t i = 2; i < 13; i++)
        frame[13] ^= frame[i];

    if (SerialSendArray(consoleSerial, frame, sizeof(frame)) == sizeof(frame))
    {
        isHardwareDirty = 0;
        hardwareTick = TimerGetTick();
    }
}

static void ConsoleSendReporter()
{
    ReporterData report;
    ReporterGet(&report);
    uint8_t frame[61] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_REPORTER, 56U };
    uint8_t checksum = 0;
    frame[4] = (uint8_t)report.source;
    frame[5] = (uint8_t)report.code;
    frame[6] = (uint8_t)report.mode;
    frame[7] = report.hasError | (report.hasSnapshot << 1);
    memcpy(&frame[8], &report.tick, sizeof(uint32_t));
    memcpy(&frame[12], &report.sequence, sizeof(uint32_t));
    frame[16] = (uint8_t)report.snapshot.type;
    frame[17] = report.snapshot.state;
    frame[18] = report.snapshot.detail;
    if (report.hasSnapshot && report.snapshot.type == reporterSnapshotControl)
    {
        const ReporterControlData* data = &report.snapshot.data.control;
        float values[] = { data->pitch, data->roll, data->pitchRate, data->speed, data->targetSpeed, data->leftDuty, data->rightDuty };
        frame[19] = data->isDataValid | (data->motorFlags << 1);
        memcpy(&frame[20], values, sizeof(values));
        memcpy(&frame[52], &data->attitudeAgeMs, sizeof(uint32_t));
        memcpy(&frame[56], &data->outputAgeMs, sizeof(uint32_t));
    }
    else if (report.hasSnapshot && report.snapshot.type == reporterSnapshotMotion)
    {
        const ReporterMotionData* data = &report.snapshot.data.motion;
        float values[] = { data->x, data->y, data->distance, data->error, data->angle };
        memcpy(&frame[20], values, sizeof(values));
        memcpy(&frame[48], &data->pointCount, sizeof(uint16_t));
    }
    for (uint8_t i = 2U; i < 60U; i++)
        checksum ^= frame[i];
    frame[60] = checksum;
    if (SerialSendArray(consoleSerial, frame, sizeof(frame)) == sizeof(frame))
        reporterTick = TimerGetTick();
}

static void ConsoleSendGoal(const TelemetryData* data)
{
    uint8_t frame[15] = { CONSOLE_HEADER_0, CONSOLE_HEADER_1, CONSOLE_FRAME_GOAL, 10U };
    uint8_t checksum = 0;

    frame[4] = data->mode.mode;
    frame[5] = data->isGoalValid;
    memcpy(&frame[6], &data->goalError, sizeof(float));
    memcpy(&frame[10], &data->goalYawError, sizeof(float));
    for (uint8_t i = 2U; i < 14U; i++)
        checksum ^= frame[i];
    frame[14] = checksum;
    SerialSendArray(consoleSerial, frame, sizeof(frame));
}

static void ConsoleSendTelemetry(uint32_t period, uint8_t sendDiagnostics)
{
    TelemetryData data;
    uint8_t frame[CONSOLE_TELEMETRY_EXT_SIZE + 5U];
    uint32_t now = TimerGetTick();
    uint32_t periods = (now - telemetryScheduleTick) / period;
    uint8_t checksum = 0;
    uint8_t i;

    TelemetryRead(&data);
    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_TELEMETRY;
    frame[3] = isExtended ? CONSOLE_TELEMETRY_EXT_SIZE : 63U;
    memcpy(&frame[4], data.values, sizeof(data.values));
    frame[64] = data.flags;
    frame[65] = data.balanceState;
    frame[66] = data.ioFlags;

    telemetryScheduleTick += periods * period;
    telemetrySeq += periods;
    if (isExtended)
    {
        frame[67] = CONSOLE_PROTOCOL_VERSION;
        memcpy(&frame[68], &now, sizeof(now));
        memcpy(&frame[72], &telemetrySeq, sizeof(telemetrySeq));
        frame[76] = data.mode.mode;
        frame[77] = data.mode.phase;
        frame[78] = data.mode.error;
        frame[79] = data.mode.lap;
        frame[80] = data.mode.targetLaps;
        frame[81] = data.pathState;
        memcpy(&frame[82], &data.pointCount, sizeof(data.pointCount));
        frame[84] = (uint8_t)(data.mode.canStart | (data.mode.isActive << 1) |
            (data.isPathSaved << 2) | (data.storageState << 3));
    }
    uint8_t end = frame[3] + 4U;
    for (i = 2U; i < end; i++)
        checksum ^= frame[i];
    frame[end] = checksum;

    SerialSendArray(consoleSerial, frame, (uint16_t)(end + 1U));
    if (isExtended && sendDiagnostics)
    {
        ConsoleSendGoal(&data);
        if (now - reporterTick >= 500U)
            ConsoleSendReporter();
    }
    telemetryTick = now;
}

static void ConsoleSendFilter()
{
    const AttitudeData* attitude = &EstimatorGet()->attitude;
    const BalanceData* balance = BalanceGet();
    uint8_t frame[40];
    uint8_t flags = 0;
    uint8_t checksum = 0;
    uint8_t i;

    if (attitude->isValid)
        flags |= (uint8_t)(1U << 0);
    if (attitude->isKalmanValid)
        flags |= (uint8_t)(1U << 1);

    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_FILTER;
    frame[3] = 13U;
    memcpy(&frame[4], &attitude->rawPitch, sizeof(float));
    memcpy(&frame[8], &attitude->compPitch, sizeof(float));
    memcpy(&frame[12], &attitude->kalmanPitch, sizeof(float));
    frame[16] = flags;

    for (i = 2U; i < 17U; i++)
        checksum ^= frame[i];
    frame[17] = checksum;

    frame[18] = CONSOLE_HEADER_0;
    frame[19] = CONSOLE_HEADER_1;
    frame[20] = CONSOLE_FRAME_FILTER_EXTRA;
    frame[21] = 17U;
    memcpy(&frame[22], &attitude->mahonyRoll, sizeof(float));
    memcpy(&frame[26], &attitude->mahonyPitch, sizeof(float));
    memcpy(&frame[30], &attitude->mahonyYaw, sizeof(float));
    memcpy(&frame[34], &balance->filteredPitchRate, sizeof(float));
    frame[38] = (attitude->isMahonyValid ? 1U : 0U) | (balance->state == balanceRunning ? 2U : 0U);
    checksum = 0;
    for (i = 20U; i < 39U; i++)
        checksum ^= frame[i];
    frame[39] = checksum;

    SerialSendArray(consoleSerial, frame, sizeof(frame));
    filterTick = TimerGetTick();
}

static void ConsoleSendPID()
{
    float values[EDITOR_PARAMETER_COUNT] = { 0.0f };
    uint8_t frame[5U + sizeof(values)];
    uint8_t checksum = 0;
    uint8_t groupId;
    uint8_t itemIndex;
    uint8_t slot = 0;
    uint8_t i;

    for (groupId = 0; groupId < parameterGroupCount; groupId++)
    {
        if (groupId == parameterPitchSource && !(syncFeatures & CONSOLE_SYNC_PITCH_SOURCE))
            break;
        if (groupId == parameterRemoteRamp && !(syncFeatures & CONSOLE_SYNC_REMOTE_RAMP))
            break;
        if (groupId == parameterYawRateExtra && !(syncFeatures & CONSOLE_SYNC_YAW_RATE_EXTRA))
            break;
        if (groupId == parameterLoop2TurnLead && !(syncFeatures & CONSOLE_SYNC_TURN_LEAD))
            break;
        if (groupId == parameterLoop1GoalDecel && !(syncFeatures & CONSOLE_SYNC_GOAL_DECEL))
            break;
        if (groupId == parameterSpeedFeedForward && !(syncFeatures & CONSOLE_SYNC_SPEED_FF))
            break;
        if (groupId == parameterYawRateFeedForward && !(syncFeatures & CONSOLE_SYNC_LOOP2_MOTION))
            break;
        const ParameterGroup* group = EditorConfigGet((ParameterGroupId)groupId);
        if (!group)
            continue;
        for (itemIndex = 0; itemIndex < group->count && slot < EDITOR_PARAMETER_COUNT; itemIndex++, slot++)
            EditorRead(group, itemIndex, &values[slot]);
    }

    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_PID_V2;
    frame[3] = (uint8_t)(slot * sizeof(float));
    memcpy(&frame[4], values, slot * sizeof(float));

    for (i = 2U; i < (uint8_t)(4U + frame[3]); i++)
        checksum ^= frame[i];
    frame[4U + frame[3]] = checksum;

    if (SerialSendArray(consoleSerial, frame, (uint16_t)(5U + frame[3])) == (uint16_t)(5U + frame[3]))
    {
        isPidDirty = 0;
        pidRevision = EditorGetRevision();
        pidTick = TimerGetTick();
    }
}

static void ConsoleSendGreyscale()
{
    const GreyscaleData* data = GreyscaleGetData();
    uint8_t frame[18];
    uint8_t flags = 0;
    uint8_t checksum = 0;
    uint8_t i;

    if (greyscale.isInitialized)
        flags |= (uint8_t)(1U << 0);
    if (data->isValid)
        flags |= (uint8_t)(1U << 1);
    if (greyscale.isNormalized)
        flags |= (uint8_t)(1U << 2);

    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_GREYSCALE;
    frame[3] = 13U;
    memcpy(&frame[4], data->values, GREYSCALE_CHANNEL_COUNT);
    frame[12] = data->digital;
    frame[13] = flags;
    frame[14] = greyscale.version;
    frame[15] = data->error;
    frame[16] = greyscale.address;

    for (i = 2U; i < 17U; i++)
        checksum ^= frame[i];
    frame[17] = checksum;

    if (SerialSendArray(consoleSerial, frame, sizeof(frame)) == sizeof(frame))
    {
        isGreyscaleDirty = 0;
        greyscaleTick = TimerGetTick();
    }
}

static uint16_t ConsoleClipU16(uint32_t value)
{
    return value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
}

static void ConsoleSendTasks()
{
    static const TaskFunction knownTasks[] =
    {
        KeyScanTask,
        OLEDRefreshTask,
        GreyscaleTask,
        EstimatorTask,
        BalanceTask,
        LogicHoldTask,
        LogicLoop1Task,
        MenuTask,
        ConsoleTask,
        IndicatorStop,
        LogicLoop2Task,
        LogicReplayTask,
        LogicRemoteTask,
        WatchdogTask
    };
    const BalanceData* balance = BalanceGet();
    const AttitudeData* attitude = &EstimatorGet()->attitude;
    const GreyscaleData* grey = GreyscaleGetData();
    const uint32_t now = TimerGetTick();
    const uint32_t counters[] =
    {
        balance->updateIntervalUs, balance->maxUpdateIntervalUs,
        consoleSerial->rxOverflowCount, consoleSerial->txRejectedCount, bluetoothSerial.rxOverflowCount
    };
    const uint16_t ages[] =
    {
        attitude->isValid ? ConsoleClipU16(now - attitude->lastTick) : UINT16_MAX,
        grey->isValid ? ConsoleClipU16(now - grey->tick) : UINT16_MAX,
        ConsoleClipU16(balance->maxImuAgeMs)
    };
    uint16_t maxLate[sizeof(knownTasks) / sizeof(knownTasks[0])];
    uint8_t frame[5U + 3U + sizeof(maxLate) / sizeof(maxLate[0]) * 13U +
                  sizeof(maxLate) + sizeof(counters) + sizeof(ages)];
    uint8_t entryCount = 0;
    uint8_t pos = 7U;
    uint8_t i;
    uint8_t checksum = 0;
    uint16_t payloadLen;

    for (i = 0; i < (uint8_t)(sizeof(knownTasks) / sizeof(knownTasks[0])); i++)
    {
        TaskStatus status;
        uint32_t period;
        uint16_t period16;
        uint16_t maxUs16;

        if (!TaskGetStatus(knownTasks[i], &status))
            continue;

        period = TaskGetPeriod(knownTasks[i]);
        period16 = ConsoleClipU16(period);
        maxUs16 = ConsoleClipU16(status.maxRunUs);
        maxLate[entryCount] = ConsoleClipU16(status.maxLateMs);

        frame[pos++] = i;
        memcpy(&frame[pos], &period16, sizeof(period16));
        pos += 2U;
        memcpy(&frame[pos], &maxUs16, sizeof(maxUs16));
        pos += 2U;
        memcpy(&frame[pos], &status.missedCount, sizeof(status.missedCount));
        pos += 4U;
        memcpy(&frame[pos], &status.runCount, sizeof(status.runCount));
        pos += 4U;
        entryCount++;
    }


    memcpy(&frame[pos], maxLate, entryCount * sizeof(maxLate[0]));
    pos += entryCount * sizeof(maxLate[0]);
    memcpy(&frame[pos], counters, sizeof(counters));
    pos += sizeof(counters);
    memcpy(&frame[pos], ages, sizeof(ages));
    pos += sizeof(ages);
    payloadLen = (uint16_t)(pos - 4U);
    frame[0] = CONSOLE_HEADER_0;
    frame[1] = CONSOLE_HEADER_1;
    frame[2] = CONSOLE_FRAME_TASKS;
    frame[3] = (uint8_t)payloadLen;
    frame[4] = TaskGetCount();
    frame[5] = MAX_TASKS;
    frame[6] = entryCount;

    for (uint16_t index = 2U; index < pos; index++)
        checksum ^= frame[index];
    frame[4U + payloadLen] = checksum;

    if (SerialSendArray(consoleSerial, frame, (uint16_t)(5U + payloadLen)) == (uint16_t)(5U + payloadLen))
    {
        isTasksDirty = 0;
        tasksTick = TimerGetTick();
    }
}

uint8_t ConsoleInit(Serial* serial, const OLED* display)
{
    isInitialized = 0;
    if (!serial || !display)
        return 0;

    debugPort = serial;
    consoleSerial = serial;
    bluetoothLastFrameTick = 0;
    bluetoothRx = (ConsoleRxParser){0};
    consoleDisplay = display;
    memset(previousBuffer, 0, sizeof(previousBuffer));
    memset(currentBuffer, 0, sizeof(currentBuffer));
    consoleRx = (ConsoleRxParser){0};
    dirtyMask = 0xFFU;
    nextPage = 0;
    isHardwareDirty = 1;
    isPidDirty = 1;
    isGreyscaleDirty = 1;
    isTasksDirty = 1;
    replyHead = 0;
    replyTail = 0;
    replyCount = 0;
    isExtended = 0;
    syncFeatures = 0;
    telemetrySeq = 0;
    hardwareTick = TimerGetTick();
    pidTick = hardwareTick;
    telemetryTick = hardwareTick;
    telemetryScheduleTick = hardwareTick;
    filterTick = hardwareTick;
    reporterTick = hardwareTick - 500U;
    greyscaleTick = hardwareTick;
    tasksTick = hardwareTick;
    menuRequest = 0;

    if (!TaskRegisterPriority(CONSOLE_PERIOD_MS, ConsoleTask, taskPriorityBackground))
        return 0;

    isInitialized = 1;
    return 1;
}

void ConsoleRequestSync()
{
    if (!isInitialized)
        return;

    dirtyMask = 0xFFU;
    nextPage = 0;
    isHardwareDirty = 1;
    isPidDirty = 1;
    isGreyscaleDirty = 1;
    isTasksDirty = 1;
}

void ConsoleTask()
{
    uint8_t page;
    uint32_t now;

    if (!isInitialized)
        return;

    now = TimerGetTick();
    if (consoleSerial == bluetooth.serial &&
        now - bluetoothLastFrameTick >= CONSOLE_BLUETOOTH_TIMEOUT_MS)
    {
        consoleSerial = debugPort;
        isExtended = 0;
        syncFeatures = 0;
        telemetryTick = now;
        telemetryScheduleTick = now;
        bluetoothRx.state = consoleRxHeader0;
        menuRequest = 0;
        BluetoothReset(&bluetooth);
        ConsoleRequestSync();
    }

    ConsolePollRx(debugPort, &consoleRx);
    if (bluetooth.serial && bluetooth.serial != debugPort)
        ConsolePollRx(bluetooth.serial, &bluetoothRx);

    if (replyCount)
    {
        ConsoleSendReply();
        return;
    }

    now = TimerGetTick();
    if (consoleSerial == bluetooth.serial)
    {
        if (consoleSerial->isTxActive || consoleSerial->txHead != consoleSerial->txTail)
            return;
        if (now - telemetryTick >= CONSOLE_BLUETOOTH_TELEMETRY_MS)
            ConsoleSendTelemetry(CONSOLE_BLUETOOTH_TELEMETRY_MS, 0);
        else if (menuRequest && MenuIsDisplayReady())
            ConsoleSendMenu();
        else if (isPidDirty || pidRevision != EditorGetRevision())
            ConsoleSendPID();
        else if (now - filterTick >= CONSOLE_BLUETOOTH_FILTER_MS)
            ConsoleSendFilter();
        return;
    }

    if (now - telemetryTick >= CONSOLE_TELEMETRY_PERIOD_MS)
        ConsoleSendTelemetry(CONSOLE_TELEMETRY_PERIOD_MS, 1);
    else if (menuRequest)
        ConsoleSendOLEDCheck();
    else if (now - filterTick >= CONSOLE_TELEMETRY_PERIOD_MS)
        ConsoleSendFilter();
    else if (isHardwareDirty || now - hardwareTick >= CONSOLE_HW_PERIOD_MS)
        ConsoleSendHardwareStatus();
    else if (isPidDirty || now - pidTick >= CONSOLE_HW_PERIOD_MS)
        ConsoleSendPID();
    else if (isGreyscaleDirty || now - greyscaleTick >= CONSOLE_GREYSCALE_PERIOD_MS)
        ConsoleSendGreyscale();
    else if (isTasksDirty || now - tasksTick >= CONSOLE_HW_PERIOD_MS)
        ConsoleSendTasks();
    else
    {
        OLEDReadBuffer(consoleDisplay, currentBuffer);
        for (page = 0; page < OLED_PAGES; page++)
        {
            if (memcmp(currentBuffer[page], previousBuffer[page], OLED_WIDTH) != 0)
                dirtyMask |= (uint8_t)(1U << page);
        }
        ConsoleSendDirtyPage();
    }
}
