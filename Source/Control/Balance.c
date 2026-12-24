#include "Balance.h"
#include "Board.h"
#include "Estimator.h"
#include "FLowPass.h"
#include "PID.h"
#include "Scheduler.h"
#include "Timer.h"
#include "Delay.h"
#include "MathUtil.h"
#include "Anchor.h"
#include "Critical.h"
#include "Calibrator.h"
#include "Reporter.h"
#include <stddef.h>

#define BALANCE_PERIOD_MS 5U
#define BALANCE_SPEED_MS 10U
#define BALANCE_TIMEOUT_MS 30U
#define BALANCE_START_PITCH MATH_DEG2RAD(5.0f)
#define BALANCE_STOP_ANGLE MATH_DEG2RAD(30.0f)
#define BALANCE_DEFAULT_MID_PITCH_DEG (-4.5f)
#define BALANCE_MAX_MID_PITCH_DEG 15.0f
#define BALANCE_MAX_SPEED 1.2f
#define BALANCE_MAX_PITCH MATH_DEG2RAD(16.0f)
#define BALANCE_MAX_DUTY 88.0f
#define BALANCE_BOOST_PEAK_DUTY 3.0f
#define BALANCE_BOOST_END_DUTY 10.0f
#define BALANCE_MAX_STEER_DUTY 30.0f
#define BALANCE_SAFETY_TICKS (BALANCE_TIMEOUT_MS / BALANCE_PERIOD_MS + 1U)

static BalanceFilterConfig filterConfig = { 0.05f, 0.005f };
static PID speedPID;
static PID pitchPID;
static BalanceData balanceData;
static float midPitch = MATH_DEG2RAD(BALANCE_DEFAULT_MID_PITCH_DEG);
static float commandSpeed;
static float commandAccel;
static float commandDecel;
static float startBoost;
static float speedFeedForward;
static float commandSteering;
static uint32_t controlTick;
static uint32_t lastOutputCycle;
static uint32_t lastSampleTick;
static float speedTime;
static FLowPass speedFilter;
static FLowPass pitchRateFilter;
static uint8_t isInitialized;
static uint8_t motorFlags;
static uint8_t motorOperation;
static volatile uint8_t safetyTicks;
static volatile uint8_t isSafetyFault;
static uint8_t BalanceDisable();

static float BalanceRampSpeed(float current, float target, float dt)
{
    float delta = target - current;
    float maxStep;
    uint8_t isDecelerating;

    if (delta == 0.0f)
        return target;

    isDecelerating = (fabsf(target) < fabsf(current)) || (current * target < 0.0f);
    maxStep = (isDecelerating ? commandDecel : commandAccel) * dt;
    if (delta > maxStep)
        return current + maxStep;
    if (delta < -maxStep)
        return current - maxStep;
    return target;
}

static void BalanceReset()
{
    PIDReset(&speedPID);
    PIDSetIntegralEnabled(&speedPID, 1);
    PIDReset(&pitchPID);
    speedTime = 0.0f;
    if (speedFilter.isInitialized)
        FLowPassReset(&speedFilter, 0.0f);
    if (pitchRateFilter.isInitialized)
        FLowPassReset(&pitchRateFilter, 0.0f);
    balanceData.filteredPitchRate = 0.0f;
    commandSpeed = 0.0f;
    commandAccel = BALANCE_DEFAULT_ACCEL;
    commandDecel = BALANCE_DEFAULT_DECEL;
    commandSteering = 0.0f;
    balanceData.targetSpeed = 0.0f;
    balanceData.targetPitch = midPitch;
    balanceData.balanceDuty = 0.0f;
    balanceData.steeringDuty = 0.0f;
    balanceData.leftDuty = 0.0f;
    balanceData.rightDuty = 0.0f;
}

static ReporterSnapshot BalanceSnapshot()
{
    const EstimatorData* input = EstimatorGet();
    ReporterSnapshot snapshot = { .type = reporterSnapshotControl, .state = (uint8_t)balanceData.state, .detail = motorOperation };
    snapshot.data.control = (ReporterControlData)
    {
        input->attitude.pitch, input->attitude.roll, input->attitude.pitchRate,
        input->odometry.speed, balanceData.targetSpeed, balanceData.leftDuty, balanceData.rightDuty,
        TimerGetTick() - input->attitude.lastTick, TimerGetTick() - balanceData.lastOutputTick,
        input->attitude.isValid && input->odometry.isValid, motorFlags
    };
    return snapshot;
}

static void BalanceFault(ReporterCode code)
{
    ReporterSnapshot snapshot = BalanceSnapshot();
    ReporterSet(reporterBalance, code);
    BalanceReset();
    BalanceDisable();
    snapshot.data.control.motorFlags |= motorFlags;
    ReporterSetSnapshot(reporterBalance, code, &snapshot);
    balanceData.state = balanceFault;
}

static uint8_t BalanceDisable()
{
    const BoardHardwareStatus* hardware = BoardGetHardwareStatus();
    uint8_t isLeftStopped;
    uint8_t isRightStopped;

    isLeftStopped = !hardware->motorLeftFlag || MotorDisable(&motorLeft);
    isRightStopped = !hardware->motorRightFlag || MotorDisable(&motorRight);
    if (isLeftStopped && isRightStopped)
    {
        safetyTicks = 0;
        balanceData.isOutputEnabled = 0;
    }
    if (!isLeftStopped || !isRightStopped)
    {
        motorOperation = 3;
        motorFlags |= (!isLeftStopped ? 4U : 0U) | (!isRightStopped ? 8U : 0U);
        ReporterSet(reporterBalance, ERR_BAL_STOP);
    }
    return isLeftStopped && isRightStopped;
}

uint8_t BalanceInit()
{
    isInitialized = 0;
    if (!BalanceDisable())
    {
        BalanceFault(ERR_BAL_STOP);
        return 0;
    }
    isSafetyFault = 0;

    speedPID = (PID){ .outputLimit = BALANCE_MAX_PITCH, .integralLimit = BALANCE_MAX_PITCH };
    pitchPID = (PID){ .outputLimit = BALANCE_MAX_DUTY };
    balanceData = (BalanceData){0};
    BalanceReset();
    controlTick = TimerGetTick();
    lastSampleTick = EstimatorGet()->sampleTick;

    if (!PIDInit(&speedPID) || !PIDInit(&pitchPID) || !FLowPassInit(&speedFilter, filterConfig.speedTau, 0.0f) ||
        !FLowPassInit(&pitchRateFilter, filterConfig.pitchRateTau, 0.0f))
    {
        BalanceFault(ERR_BAL_CALC);
        return 0;
    }

    if (!TaskRegisterPriority(BALANCE_PERIOD_MS, BalanceTask, taskPriorityBalance))
    {
        ReporterSnapshot snapshot = { .type = reporterSnapshotSystem, .detail = reporterObjectBalance };
        ReporterSetSnapshot(reporterSystem, ERR_SYS_TASK_REGISTER, &snapshot);
        BalanceFault(ERR_BAL_CALC);
        return 0;
    }
    isInitialized = 1;
    return 1;
}

void BalanceSafetyTick()
{

    if (safetyTicks && --safetyTicks == 0U)
    {
        BoardMotionEmergencyStop();
        ReporterSet(reporterBalance, ERR_BAL_SAFETY_TIMEOUT);
        isSafetyFault = 1;
    }
}

const char* BalanceGetConfigError()
{
    PIDGains positionGains;

    if (!isInitialized || pitchPID.kp == 0.0f)
        return "Set Pitch Kp";
    if (speedPID.kp == 0.0f)
        return "Set Speed Kp";
    if (!AnchorGetGains(&positionGains) || positionGains.kp == 0.0f)
        return "Set Position Kp";
    return NULL;
}

void BalanceStart()
{
    const BoardHardwareStatus* hardware = BoardGetHardwareStatus();

    if (!hardware->motorLeftFlag || !hardware->motorRightFlag || !hardware->encoderLeftFlag || !hardware->encoderRightFlag || !hardware->mpu6050Flag)
        return;
    if (!isInitialized || BalanceGetConfigError() || isSafetyFault || !EstimatorCheckReady() ||
        EstimatorGet()->isFault || balanceData.state != balanceStopped || CalibratorGet()->state == calibratorRunning)
        return;

    BalanceStop();
    if (balanceData.state == balanceStopped)
    {
        motorFlags = 0;
        motorOperation = 0;
        balanceData.updateIntervalUs = 0;
        balanceData.maxUpdateIntervalUs = 0;
        balanceData.maxImuAgeMs = 0;
        balanceData.state = balanceWaiting;
    }
}

void BalanceStop()
{
    ReporterSnapshot snapshot = BalanceSnapshot();
    BalanceReset();
    balanceData.state = BalanceDisable() ? balanceStopped : balanceFault;
    if (balanceData.state == balanceStopped)
        isSafetyFault = 0;
    else
    {
        snapshot.detail = 3;
        snapshot.data.control.motorFlags |= motorFlags;
        ReporterSetSnapshot(reporterBalance, ERR_BAL_STOP, &snapshot);
    }
}

uint8_t BalanceCoast()
{
    if (!isInitialized || balanceData.state != balanceStopped || balanceData.isOutputEnabled)
        return 0;

    if (!MotorStart(&motorLeft) || !MotorCoast(&motorLeft) ||
        !MotorStart(&motorRight) || !MotorCoast(&motorRight))
    {
        ReporterSet(reporterReplay, ERR_RPL_COAST);
        BalanceStop();
        return 0;
    }
    return 1;
}

uint8_t BalanceSetSpeed(float speed)
{
    return BalanceSetSpeedWithRamp(speed, BALANCE_DEFAULT_ACCEL, BALANCE_DEFAULT_DECEL);
}

uint8_t BalanceSetSpeedWithRamp(float speed, float accel, float decel)
{
    if (!isInitialized || balanceData.state != balanceRunning || !isfinite(speed) ||
        !isfinite(accel) || accel <= 0.0f || !isfinite(decel) || decel <= 0.0f)
        return 0;

    if (speed > BALANCE_MAX_SPEED)
        speed = BALANCE_MAX_SPEED;
    if (speed < -BALANCE_MAX_SPEED)
        speed = -BALANCE_MAX_SPEED;
    commandSpeed = speed;
    commandAccel = accel;
    commandDecel = decel;
    return 1;
}

uint8_t BalanceSetSteering(float duty)
{
    if (!isInitialized || !isfinite(duty) || balanceData.state != balanceRunning)
        return 0;

    if (duty > BALANCE_MAX_STEER_DUTY)
        duty = BALANCE_MAX_STEER_DUTY;
    if (duty < -BALANCE_MAX_STEER_DUTY)
        duty = -BALANCE_MAX_STEER_DUTY;
    commandSteering = duty;
    return 1;
}

uint8_t BalanceSetGains(BalanceLoop loop, float kp, float ki, float kd)
{
    if (!isInitialized)
        return 0;

    switch (loop)
    {
        case balanceSpeed: return kd == 0.0f && PIDSetGains(&speedPID, kp, ki, kd);
        case balancePitch: return ki == 0.0f && PIDSetGains(&pitchPID, kp, ki, kd);
        default: return 0;
    }
}

float BalanceGetStartBoost()
{
    return startBoost;
}

uint8_t BalanceSetStartBoost(float boost)
{
    if (!isfinite(boost) || boost < 0.0f || boost > BALANCE_MAX_START_BOOST)
        return 0;
    startBoost = boost;
    return 1;
}

float BalanceGetSpeedFeedForward()
{
    return speedFeedForward;
}

uint8_t BalanceSetSpeedFeedForward(float gain)
{
    if (!isfinite(gain) || fabsf(gain) > BALANCE_MAX_SPEED_FF)
        return 0;
    speedFeedForward = gain;
    return 1;
}

static float BalanceApplyStartBoost(float duty)
{
    float magnitude = fabsf(duty);
    if (startBoost == 0.0f || magnitude == 0.0f || magnitude >= BALANCE_BOOST_END_DUTY)
        return duty;

    float scale = magnitude <= BALANCE_BOOST_PEAK_DUTY ? magnitude / BALANCE_BOOST_PEAK_DUTY :
        (BALANCE_BOOST_END_DUTY - magnitude) / (BALANCE_BOOST_END_DUTY - BALANCE_BOOST_PEAK_DUTY);
    return copysignf(fminf(magnitude + startBoost * scale, BALANCE_MAX_DUTY), duty);
}

uint8_t BalanceUpdate(const BalanceInput* input, float dt)
{
    float balanceDuty;
    float headroom;
    float steerLimit;
    float steer;

    if (!isInitialized)
        return 0;

    if (!input || !isfinite(input->speed) || !isfinite(input->pitch) || !isfinite(input->pitchRate) || !isfinite(dt) || dt <= 0.0f || dt > BALANCE_TIMEOUT_MS * 0.001f)
    {
        BalanceFault(INV_BAL_INPUT);
        return 0;
    }

    balanceData.currentSpeed = input->speed;
    balanceData.currentPitch = input->pitch;
    balanceData.currentPitchRate = input->pitchRate;

    if (balanceData.state == balanceStopped || balanceData.state == balanceFault)
        return 0;

    if (BalanceGetConfigError())
    {
        BalanceFault(INV_BAL_CONFIG);
        return 0;
    }

    if (balanceData.state == balanceWaiting)
    {
        if (fabsf(input->pitch - midPitch) > BALANCE_START_PITCH)
            return 0;

        BalanceReset();
        FLowPassReset(&pitchRateFilter, input->pitchRate);
        balanceData.filteredPitchRate = input->pitchRate;
        balanceData.state = balanceRunning;
        return 1;
    }

    if (fabsf(input->pitch - midPitch) > BALANCE_STOP_ANGLE)
    {
        BalanceFault(ERR_BAL_PITCH);
        return 0;
    }

    balanceData.targetSpeed = BalanceRampSpeed(balanceData.targetSpeed, commandSpeed, dt);

    speedTime += dt;
    if (speedTime >= BALANCE_SPEED_MS * 0.001f)
    {
        float speedError;
        uint8_t isBrakingLag;

        if (!FLowPassUpdate(&speedFilter, input->speed, speedTime))
        {
            BalanceFault(ERR_BAL_CALC);
            return 0;
        }
        speedError = balanceData.targetSpeed - speedFilter.value;
        isBrakingLag = commandSpeed == 0.0f && balanceData.targetSpeed != 0.0f &&
            balanceData.targetSpeed * speedFilter.value > 0.0f && speedError * speedFilter.value < 0.0f;
        PIDSetIntegralEnabled(&speedPID, !isBrakingLag);
        if (!PIDUpdate(&speedPID, speedError, 0.0f, speedTime))
        {
            BalanceFault(ERR_BAL_CALC);
            return 0;
        }
        balanceData.targetPitch = midPitch + speedPID.output;
        speedTime = 0.0f;
    }

    if (!FLowPassUpdate(&pitchRateFilter, input->pitchRate, dt) ||
        !PIDUpdate(&pitchPID, balanceData.targetPitch - input->pitch, pitchRateFilter.value, dt))
    {
        BalanceFault(ERR_BAL_CALC);
        return 0;
    }
    balanceData.filteredPitchRate = pitchRateFilter.value;

    balanceDuty = MathClamp(pitchPID.output + speedFeedForward * balanceData.targetSpeed, -BALANCE_MAX_DUTY, BALANCE_MAX_DUTY);
    headroom = BALANCE_MAX_DUTY - fabsf(balanceDuty);
    if (headroom < 0.0f)
        headroom = 0.0f;
    steerLimit = headroom < BALANCE_MAX_STEER_DUTY ? headroom : BALANCE_MAX_STEER_DUTY;
    steer = commandSteering;
    if (steer > steerLimit)
        steer = steerLimit;
    if (steer < -steerLimit)
        steer = -steerLimit;

    balanceData.balanceDuty = balanceDuty;
    balanceData.steeringDuty = steer;
    balanceData.leftDuty = BalanceApplyStartBoost(balanceDuty - steer);
    balanceData.rightDuty = BalanceApplyStartBoost(balanceDuty + steer);
    return 1;
}

void BalanceTask()
{
    const EstimatorData* estimator;
    BalanceInput input;
    uint32_t now;
    uint32_t elapsed;
    uint8_t isLeftValid;
    uint8_t isRightValid;
    uint8_t hadOutput;
    uint32_t primask;
    ReporterCode faultCode = EXC_BAL_ESTIMATOR;

    if (!isInitialized)
        return;
    if (isSafetyFault)
    {
        if (balanceData.state == balanceFault && !balanceData.isOutputEnabled)
            return;
        faultCode = ERR_BAL_SAFETY_TIMEOUT;
        goto fault;
    }
    if (!EstimatorCheckReady())
    {
        if (balanceData.state == balanceRunning || balanceData.isOutputEnabled)
            goto fault;
        return;
    }

    estimator = EstimatorGet();
    now = TimerGetTick();

    if (estimator->isFault)
    {
        if (balanceData.state == balanceRunning || balanceData.state == balanceWaiting || balanceData.isOutputEnabled)
            goto fault;
        return;
    }

    if (balanceData.state == balanceRunning)
    {
        if (!estimator->attitude.isValid || !estimator->attitude.isCalibrated || !estimator->odometry.isValid)
        {
            faultCode = INV_BAL_DATA;
            goto fault;
        }
        if (now - estimator->attitude.lastTick > BALANCE_TIMEOUT_MS)
        {
            faultCode = ERR_BAL_IMU_TIMEOUT;
            goto fault;
        }
        if (now - controlTick > BALANCE_TIMEOUT_MS)
        {
            faultCode = ERR_BAL_CONTROL_TIMEOUT;
            goto fault;
        }
    }

    if (!estimator->attitude.isValid || !estimator->odometry.isValid || estimator->sampleTick == lastSampleTick)
        return;

    lastSampleTick = estimator->sampleTick;

    if (balanceData.state == balanceWaiting && (fabsf(estimator->attitude.roll) > BALANCE_START_PITCH ||
        fabsf(estimator->attitude.sourcePitch - midPitch) > BALANCE_START_PITCH || !estimator->attitude.isCalibrated))
        return;
    if (balanceData.state == balanceRunning && fabsf(estimator->attitude.roll) > BALANCE_STOP_ANGLE)
    {
        faultCode = ERR_BAL_ROLL;
        goto fault;
    }
    if (balanceData.state == balanceRunning && fabsf(estimator->attitude.sourcePitch - midPitch) > BALANCE_STOP_ANGLE)
    {
        faultCode = ERR_BAL_PITCH;
        goto fault;
    }

    elapsed = estimator->sampleTick - controlTick;
    controlTick = estimator->sampleTick;
    balanceData.currentPosition = estimator->odometry.position;
    balanceData.currentSpeed = estimator->odometry.speed;
    balanceData.currentPitch = estimator->attitude.pitch;
    balanceData.currentPitchRate = estimator->attitude.pitchRate;

    if (balanceData.state == balanceStopped || balanceData.state == balanceFault)
        return;

    input = (BalanceInput){ estimator->odometry.speed, estimator->attitude.pitch, estimator->attitude.pitchRate };
    if (balanceData.state == balanceWaiting)
        elapsed = BALANCE_PERIOD_MS;
    if (!elapsed)
        return;

    BalanceUpdate(&input, elapsed * 0.001f);
    if (balanceData.state != balanceRunning)
    {
        if (balanceData.isOutputEnabled && !BalanceDisable())
            BalanceFault(ERR_BAL_STOP);
        return;
    }


    primask = CriticalEnter();
    if (isSafetyFault)
    {
        CriticalExit(primask);
        faultCode = ERR_BAL_SAFETY_TIMEOUT;
        goto fault;
    }
    hadOutput = balanceData.isOutputEnabled;
    if (!hadOutput)
    {
        isLeftValid = MotorStart(&motorLeft);
        isRightValid = MotorStart(&motorRight);
        balanceData.isOutputEnabled = isLeftValid || isRightValid;
        if (!isLeftValid || !isRightValid)
        {
            motorFlags = (!isLeftValid ? 1U : 0U) | (!isRightValid ? 2U : 0U);
            motorOperation = 1;
            faultCode = ERR_BAL_MOTOR;
            CriticalExit(primask);
            goto fault;
        }
    }
    isLeftValid = MotorSetDuty(&motorLeft, balanceData.leftDuty);
    isRightValid = MotorSetDuty(&motorRight, balanceData.rightDuty);
    if (!isLeftValid || !isRightValid)
    {
        motorFlags = (!isLeftValid ? 1U : 0U) | (!isRightValid ? 2U : 0U);
        motorOperation = 2;
        faultCode = ERR_BAL_MOTOR;
        CriticalExit(primask);
        goto fault;
    }
    safetyTicks = BALANCE_SAFETY_TICKS;
    CriticalExit(primask);

    uint32_t outputCycle = DelayGetCycleCount();
    if (hadOutput)
    {
        balanceData.updateIntervalUs = DelayCyclesToUs(outputCycle - lastOutputCycle);
        if (balanceData.updateIntervalUs > balanceData.maxUpdateIntervalUs)
            balanceData.maxUpdateIntervalUs = balanceData.updateIntervalUs;
    }
    lastOutputCycle = outputCycle;
    balanceData.lastOutputTick = TimerGetTick();
    uint32_t imuAge = balanceData.lastOutputTick - estimator->sampleTick;
    if (imuAge > balanceData.maxImuAgeMs)
        balanceData.maxImuAgeMs = imuAge;
    return;

fault:
    BalanceFault(faultCode);
}

const BalanceData* BalanceGet()
{
    return &balanceData;
}

uint8_t BalanceGetGains(BalanceLoop loop, PIDGains* gains)
{
    const PID* pid;

    if (!isInitialized || !gains)
        return 0;

    switch (loop)
    {
        case balanceSpeed: pid = &speedPID; break;
        case balancePitch: pid = &pitchPID; break;
        default: return 0;
    }
    return PIDGetGains(pid, gains);
}

uint8_t BalanceGetMidPitchDeg(float* degrees)
{
    if (!isInitialized || !degrees)
        return 0;

    *degrees = MATH_RAD2DEG(midPitch);
    return 1;
}

uint8_t BalanceSetMidPitchDeg(float degrees)
{
    if (!isInitialized || !isfinite(degrees) || fabsf(degrees) > BALANCE_MAX_MID_PITCH_DEG)
        return 0;

    midPitch = MATH_DEG2RAD(degrees);
    if (balanceData.state == balanceStopped || balanceData.state == balanceWaiting)
        balanceData.targetPitch = midPitch;
    return 1;
}

BalanceFilterConfig BalanceGetFilterConfig()
{
    return filterConfig;
}

uint8_t BalanceSetFilterConfig(const BalanceFilterConfig* config)
{
    if (!config ||
        !isfinite(config->speedTau) || config->speedTau < 0.001f || config->speedTau > 1.0f ||
        !isfinite(config->pitchRateTau) || config->pitchRateTau < 0.001f || config->pitchRateTau > 0.1f)
        return 0;
    speedFilter.tau = config->speedTau;
    pitchRateFilter.tau = config->pitchRateTau;
    filterConfig = *config;
    return 1;
}
