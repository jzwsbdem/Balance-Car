#include "Telemetry.h"
#include "Board.h"
#include "Estimator.h"
#include "Balance.h"
#include "LogicHold.h"
#include "LogicLoop1.h"
#include "LogicLoop2.h"
#include "LogicReplay.h"
#include "LogicRemote.h"
#include "Car.h"
#include "Indicator.h"
#include "Persister.h"

TelemetryMode TelemetryGetMode()
{
    const BalanceData* balance = BalanceGet();
    const LogicHoldData* hold = LogicHoldGet();
    const LogicLoop1Data* loop1 = LogicLoop1Get();
    const LogicLoop2Data* loop2 = LogicLoop2Get();
    const LogicReplayData* replay = LogicReplayGet();
    const LogicRemoteData* remote = LogicRemoteGet();
    CarMode selected = CarGetMode();
    TelemetryMode mode = { .mode = (uint8_t)selected, .canStart = CarCanStart() };
    switch (selected)
    {
        case carHold:
            mode.phase = (uint8_t)balance->state;
            mode.isActive = hold->isActive;
            break;
        case carLoop1:
            mode.phase = (uint8_t)loop1->state;
            mode.error = (uint8_t)loop1->error;
            mode.isActive = loop1->isActive;
            break;
        case carLoop2:
            mode.phase = (uint8_t)loop2->state;
            mode.error = (uint8_t)loop2->error;
            mode.isActive = loop2->isActive;
            mode.lap = loop2->currentLap;
            mode.targetLaps = loop2->targetLaps;
            break;
        case carReplay:
            mode.phase = (uint8_t)replay->state;
            mode.error = (uint8_t)replay->error;
            mode.isActive = replay->isActive;
            break;
        case carRemote:
            mode.phase = (uint8_t)remote->state;
            mode.isActive = remote->isActive;
            break;
        default:
            break;
    }
    return mode;
}

static uint8_t TelemetryReadLED(const LED* led)
{
    GPIO_PinState activeState;

    if (!led || !led->port)
        return 0;
    activeState = led->isActiveHigh ? GPIO_PIN_SET : GPIO_PIN_RESET;
    return HAL_GPIO_ReadPin(led->port, led->pin) == activeState;
}

void TelemetryRead(TelemetryData* data)
{
    const EstimatorData* estimator = EstimatorGet();
    const BalanceData* balance = BalanceGet();
    const LogicHoldData* hold = LogicHoldGet();
    const LogicLoop1Data* loop1 = LogicLoop1Get();
    const LogicLoop2Data* loop2 = LogicLoop2Get();
    const LogicReplayData* replay = LogicReplayGet();
    const LogicRemoteData* remote = LogicRemoteGet();
    TelemetryMode mode = TelemetryGetMode();
    uint8_t isLoop1Holding = loop1->isActive && loop1->isPositionSet;
    uint8_t isLoop2Holding = loop2->isActive && loop2->isPositionSet;
    uint8_t isReplayHolding = replay->isActive && replay->isPositionSet;
    uint8_t isRemoteHolding = remote->isActive && remote->isPositionSet;
    uint8_t flags = 0;
    uint8_t ioFlags = 0;

    data->values[0] = balance->targetPitch;
    data->values[1] = estimator->attitude.pitch;
    data->values[2] = estimator->attitude.pitchRate;
    data->values[3] = estimator->attitude.roll;
    data->values[4] = balance->targetSpeed;
    data->values[5] = estimator->odometry.speed;
    data->values[6] = estimator->odometry.leftSpeed;
    data->values[7] = estimator->odometry.rightSpeed;
    data->values[8] = isRemoteHolding ? remote->targetPosition : (isReplayHolding ? replay->targetPosition : (isLoop2Holding ? loop2->targetPosition : (isLoop1Holding ? loop1->targetPosition : hold->targetPosition)));
    data->values[9] = estimator->odometry.position;
    data->values[10] = balance->balanceDuty;
    data->values[11] = estimator->attitude.yaw;
    data->values[12] = estimator->attitude.yawRate;
    data->values[13] = balance->steeringDuty;
    data->values[14] = loop2->isActive ? loop2->linePosition : loop1->linePosition;

    if (EstimatorCheckReady())
        flags |= (uint8_t)(1U << 0);
    if (estimator->isFault)
        flags |= (uint8_t)(1U << 1);
    if (estimator->attitude.isCalibrated)
        flags |= (uint8_t)(1U << 2);
    if (estimator->attitude.isValid)
        flags |= (uint8_t)(1U << 3);
    if (balance->isOutputEnabled)
        flags |= (uint8_t)(1U << 4);
    if (balance->state == balanceRunning && ((hold->isActive && hold->isPositionSet) || isLoop1Holding || isLoop2Holding || isReplayHolding || isRemoteHolding))
        flags |= (uint8_t)(1U << 5);
    if ((loop1->isActive && loop1->state >= loop1SegAB && loop1->state <= loop1SegDA) || (loop2->isActive && loop2->state >= loop2AlignA && loop2->state <= loop2SegDA) || (replay->isActive && (replay->state == replayRunning || replay->state == replayTurning)) || (remote->isActive && remote->state == remoteRunning && !remote->isPositionSet))
        flags |= (uint8_t)(1U << 6);
    if (IndicatorIsActive())
        flags |= (uint8_t)(1U << 7);

    if (TelemetryReadLED(&led1))
        ioFlags |= (uint8_t)(1U << 0);
    if (TelemetryReadLED(&led2))
        ioFlags |= (uint8_t)(1U << 1);
    if (mode.mode == carRemote)
        ioFlags |= (uint8_t)(1U << 2);
    ioFlags |= (uint8_t)(remote->source << 3);

    data->mode = mode;
    data->flags = flags;
    data->ioFlags = ioFlags;
    data->balanceState = (uint8_t)balance->state;
    data->pathState = (uint8_t)replay->pathState;
    data->isPathSaved = replay->isSavedInFlash;
    data->pointCount = replay->pointCount;
    data->storageState = (uint8_t)PersisterGetStatus();
    data->goalError = 0.0f;
    data->goalYawError = 0.0f;
    data->isGoalValid = 0;
    if (mode.mode == carLoop1)
    {
        data->goalError = loop1->goalError;
        data->goalYawError = loop1->goalYawError;
        data->isGoalValid = loop1->isGoalValid;
    }
    else if (mode.mode == carLoop2)
    {
        data->goalError = loop2->goalError;
        data->isGoalValid = loop2->isGoalValid;
    }
    else if (mode.mode == carReplay)
    {
        data->goalError = replay->goalError;
        data->isGoalValid = replay->isGoalValid;
    }
}
