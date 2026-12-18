#include "Estimator.h"
#include "Board.h"
#include "Scheduler.h"
#include "Timer.h"
#include "Balance.h"
#include "Reporter.h"
#include "Car.h"

#define ESTIMATOR_PERIOD_MS 5U
#define ESTIMATOR_ODOMETRY_MS 20U
#define ESTIMATOR_MPU_TIMEOUT_MS 15U
#define ESTIMATOR_MPU_MAX_FAILS 3U
#define ESTIMATOR_LEFT_DIAMETER 0.048f
#define ESTIMATOR_RIGHT_DIAMETER 0.048f
#define ESTIMATOR_WHEEL_TRACK 0.150f

static Odometry odometry;
static OdometryConfig config;
static EstimatorData estimatorData;
static uint32_t encoderTick;
static uint32_t mpuRequestTick;
static uint8_t mpuFailCount;
static uint8_t isMpuStopped;
static uint8_t isInitialized;

static void EstimatorMpuFail(ReporterCode code)
{
    uint8_t isReset;

    ReporterSet(reporterEstimator, code);
    estimatorData.isFault = 1;
    mpuFailCount++;
    isReset = MPU6050ResetRead(&mpu6050);
    isMpuStopped = !isReset || mpuFailCount >= ESTIMATOR_MPU_MAX_FAILS;
    if (!isReset)
        ReporterSet(reporterEstimator, ERR_EST_IMU_RESET);
}

uint8_t EstimatorInit()
{
    OdometryConfig initialConfig =
    {
        ESTIMATOR_LEFT_DIAMETER,
        ESTIMATOR_RIGHT_DIAMETER,
        encoderLeft.countsPerRev,
        encoderRight.countsPerRev,
        ESTIMATOR_WHEEL_TRACK
    };

    isInitialized = 0;
    estimatorData = (EstimatorData){0};
    AttitudeInit();

    if (!OdometryInit(&odometry, &initialConfig))
    {
        ReporterSet(reporterSystem, ERR_SYS_MODULE_INIT);
        return 0;
    }
    if (!TaskRegisterPriority(ESTIMATOR_PERIOD_MS, EstimatorTask, taskPriorityEstimator))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        return 0;
    }

    config = initialConfig;
    encoderTick = TimerGetTick();
    mpuRequestTick = encoderTick;
    mpuFailCount = 0;

    isMpuStopped = !mpu6050.isInitialized;
    estimatorData.isFault = isMpuStopped;

    estimatorData.attitude = *AttitudeGet();
    estimatorData.odometry = odometry.data;
    isInitialized = 1;
    return 1;
}

OdometryConfig EstimatorGetConfig()
{
    return config;
}

uint8_t EstimatorSetConfig(const OdometryConfig* next)
{
    Odometry updated = {0};
    if (!isInitialized || CarIsBusy() || !OdometryInit(&updated, next))
        return 0;
    if (next->leftWheelDiameter < ESTIMATOR_MIN_DIAMETER || next->leftWheelDiameter > ESTIMATOR_MAX_DIAMETER ||
        next->rightWheelDiameter < ESTIMATOR_MIN_DIAMETER || next->rightWheelDiameter > ESTIMATOR_MAX_DIAMETER ||
        next->wheelTrack < ESTIMATOR_MIN_TRACK || next->wheelTrack > ESTIMATOR_MAX_TRACK ||
        next->leftCountsPerRev < ESTIMATOR_MIN_COUNTS || next->leftCountsPerRev > ESTIMATOR_MAX_COUNTS ||
        next->rightCountsPerRev < ESTIMATOR_MIN_COUNTS || next->rightCountsPerRev > ESTIMATOR_MAX_COUNTS)
        return 0;
    if (next->leftWheelDiameter == config.leftWheelDiameter && next->rightWheelDiameter == config.rightWheelDiameter &&
        next->wheelTrack == config.wheelTrack && next->leftCountsPerRev == config.leftCountsPerRev && next->rightCountsPerRev == config.rightCountsPerRev)
        return 1;

    config = *next;
    encoderLeft.countsPerRev = config.leftCountsPerRev;
    encoderRight.countsPerRev = config.rightCountsPerRev;
    EncoderReset(&encoderLeft);
    EncoderReset(&encoderRight);
    odometry = updated;
    estimatorData.odometry = odometry.data;
    encoderTick = TimerGetTick();
    return 1;
}

uint8_t EstimatorSetPitchSource(PitchSource source)
{
    if (!isInitialized || CarIsBusy() || !AttitudeSetPitchSource(source))
        return 0;

    estimatorData.attitude = *AttitudeGet();
    return 1;
}

void EstimatorResetOdometry()
{
    if (!isInitialized)
        return;

    OdometryReset(&odometry);
    encoderTick = TimerGetTick();
    estimatorData.odometry = odometry.data;
}

uint8_t EstimatorRecover()
{
    const BalanceData* balance = BalanceGet();

    if (!isInitialized || balance->state != balanceStopped || balance->isOutputEnabled)
        return 0;

    isMpuStopped = 1;
    estimatorData.isFault = 1;
    estimatorData.sampleTick = 0;
    AttitudeCalibrate();
    estimatorData.attitude = *AttitudeGet();
    if (!MPU6050Recover(&mpu6050))
    {
        ReporterSet(reporterCalibrator, ERR_CAL_RECOVER);
        return 0;
    }

    mpuFailCount = 0;
    mpuRequestTick = TimerGetTick();
    isMpuStopped = 0;
    estimatorData.isFault = 0;
    return 1;
}

void EstimatorResetYaw()
{
    if (!isInitialized)
        return;

    AttitudeResetYaw();
    estimatorData.attitude.yaw = 0.0f;
}

void EstimatorTask()
{
    MPU6050Data raw;
    AttitudeInput sample;
    uint32_t now;
    uint32_t elapsed;
    uint32_t sampleTick;
    uint8_t isLeftValid;
    uint8_t isRightValid;

    if (!isInitialized)
        return;

    now = TimerGetTick();
    elapsed = now - encoderTick;
    if (elapsed >= ESTIMATOR_ODOMETRY_MS)
    {
        isLeftValid = EncoderUpdate(&encoderLeft, elapsed);
        isRightValid = EncoderUpdate(&encoderRight, elapsed);
        encoderTick = now;
        if (!isLeftValid || !isRightValid || !OdometryUpdate(&odometry, EncoderGetDelta(&encoderLeft), EncoderGetDelta(&encoderRight), elapsed * 0.001f))
        {
            ReporterSet(reporterEstimator, !isLeftValid || !isRightValid ? ERR_EST_ENCODER : ERR_EST_ODOMETRY);
            estimatorData.odometry = odometry.data;
            estimatorData.isFault = 1;
            return;
        }
        estimatorData.odometry = odometry.data;
    }

    estimatorData.attitude = *AttitudeGet();

    if (isMpuStopped)
        return;
    if (MPU6050TakeError(&mpu6050))
    {
        EstimatorMpuFail(ERR_EST_IMU_READ);
        return;
    }
    if (mpu6050.isBusy && now - mpuRequestTick > ESTIMATOR_MPU_TIMEOUT_MS)
    {
        EstimatorMpuFail(ERR_EST_IMU_TIMEOUT);
        return;
    }

    if (MPU6050TakeData(&mpu6050, &raw, &sampleTick))
    {
        mpuFailCount = 0;
        sample = (AttitudeInput){ raw.accelX, raw.accelY, raw.accelZ, raw.gyroX, raw.gyroY, raw.gyroZ };
        if (AttitudeUpdate(&sample, sampleTick))
        {
            estimatorData.sampleTick = sampleTick;
            estimatorData.isFault = 0;
        }
        else if (AttitudeGet()->isCalibrated)
            ReporterSet(reporterAttitude, ERR_ATT_UPDATE);
        estimatorData.attitude = *AttitudeGet();
    }

    if (mpu6050.isBusy)
        return;

    mpuRequestTick = now;
    if (!MPU6050StartRead(&mpu6050))
        EstimatorMpuFail(ERR_EST_IMU_START);
}

const EstimatorData* EstimatorGet()
{
    return &estimatorData;
}

uint8_t EstimatorCheckReady()
{
    return isInitialized;
}
