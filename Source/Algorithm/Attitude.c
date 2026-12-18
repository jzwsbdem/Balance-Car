#include "Attitude.h"
#include "FComplementary.h"
#include "FKalman.h"
#include "FMahony.h"
#include "MathUtil.h"

#define ATTITUDE_GRAVITY 9.80665f
#define ATTITUDE_MAX_PITCH MATH_DEG2RAD(80.0f)
#define ATTITUDE_MAX_GYRO_BIAS 0.15f
#define ATTITUDE_GYRO_TOLERANCE 0.02f
#define ATTITUDE_ACCEL_TOLERANCE 0.2f

#define ATTITUDE_CALIBRATION_SAMPLES 200U
#define ATTITUDE_CALIBRATION_GRAVITY_ERROR 0.10f
#define ATTITUDE_MAX_SAMPLE_MS 30U

static const int8_t axisMap[3] = { 1, 2, 3 };
static AttitudeData attitude;
static PitchSource pitchSource = pitchComplementary;
static AttitudeFilterConfig filterConfig =
{
    .complementaryTau = 0.5f,
    .qAngle = 1e-5f,
    .qBias = 1e-7f,
    .rAngle = 1e-3f,
    .mahonyKp = 2.0f,
    .mahonyKi = 0.05f,
    .referenceFullError = 0.02f,
    .referenceMaxError = 0.10f
};
static FComplementary rollFilter;
static FComplementary pitchFilter;
static FKalman kalmanPitchFilter;
static FMahony mahonyFilter;
static float gyroBias[3];
static float gyroMean[3];
static float calibrationAccel[3];
static uint16_t calibrationCount;
static uint32_t sampleTick;
static uint8_t isSampled;
static uint8_t isInitialized;

static float AttitudeMapAxis(float x, float y, float z, int8_t axis)
{
    float values[3] = { x, y, z };

    return axis > 0 ? values[axis - 1] : -values[-axis - 1];
}

static void AttitudeInvalidate()
{
    attitude.isValid = 0;
    attitude.isKalmanValid = 0;
    attitude.isMahonyValid = 0;
    rollFilter.isInitialized = 0;
    pitchFilter.isInitialized = 0;
    kalmanPitchFilter.isInitialized = 0;
    mahonyFilter.isInitialized = 0;
    calibrationCount = 0;
    isSampled = 0;
}

static uint8_t AttitudeCalibrateSample(const AttitudeInput* sample, float accelerationError)
{
    float gyro[3] = { sample->gyroX, sample->gyroY, sample->gyroZ };
    float accel[3] = { sample->accelX, sample->accelY, sample->accelZ };
    uint8_t i;

    if (!isfinite(accelerationError) || accelerationError > ATTITUDE_CALIBRATION_GRAVITY_ERROR)
    {
        calibrationCount = 0;
        return 0;
    }

    for (i = 0; i < 3; i++)
    {
        if (fabsf(gyro[i]) > ATTITUDE_MAX_GYRO_BIAS || (calibrationCount && (fabsf(gyro[i] - gyroMean[i]) > ATTITUDE_GYRO_TOLERANCE || fabsf(accel[i] - calibrationAccel[i]) > ATTITUDE_ACCEL_TOLERANCE)))
        {
            calibrationCount = 0;
            return 0;
        }
    }

    calibrationCount++;
    for (i = 0; i < 3; i++)
    {
        gyroMean[i] += (gyro[i] - gyroMean[i]) / calibrationCount;
        calibrationAccel[i] += (accel[i] - calibrationAccel[i]) / calibrationCount;
    }

    if (calibrationCount < ATTITUDE_CALIBRATION_SAMPLES)
        return 0;

    if (fabsf(atan2f(calibrationAccel[0], hypotf(calibrationAccel[1], calibrationAccel[2]))) >= ATTITUDE_MAX_PITCH)
    {
        calibrationCount = 0;
        return 0;
    }
    for (i = 0; i < 3; i++)
        gyroBias[i] = gyroMean[i];

    attitude.isCalibrated = 1;
    return 1;
}

void AttitudeInit()
{
    pitchSource = pitchComplementary;
    isInitialized = 1;
    AttitudeCalibrate();
}

void AttitudeCalibrate()
{
    uint8_t i;

    attitude = (AttitudeData){0};
    rollFilter = (FComplementary){0};
    pitchFilter = (FComplementary){0};
    kalmanPitchFilter = (FKalman)
    {
        .qAngle = filterConfig.qAngle,
        .qBias = filterConfig.qBias,
        .rAngle = filterConfig.rAngle
    };
    mahonyFilter = (FMahony){ .kp = filterConfig.mahonyKp, .ki = filterConfig.mahonyKi };
    for (i = 0; i < 3; i++)
    {
        gyroBias[i] = 0.0f;
        gyroMean[i] = 0.0f;
        calibrationAccel[i] = 0.0f;
    }

    calibrationCount = 0;
    sampleTick = 0;
    isSampled = 0;
}

void AttitudeResetYaw()
{
    attitude.yaw = 0.0f;
    if (mahonyFilter.isInitialized)
    {
        attitude.isMahonyValid = FMahonyReset(&mahonyFilter, mahonyFilter.roll, mahonyFilter.pitch, 0.0f);
        attitude.mahonyYaw = 0.0f;
    }
}

uint8_t AttitudeUpdate(const AttitudeInput* input, uint32_t now)
{
    AttitudeInput sample;
    FComplementary nextRoll;
    FComplementary nextPitch;
    uint32_t elapsed = 0;
    uint8_t useReference;
    uint8_t isPitchValid = 1;
    float acceleration;
    float accelerationError;
    float referenceWeight;
    uint8_t isCalibrationSample = 0;
    float rawPitch = 0.0f;
    float accelRoll = 0.0f;
    float accelPitch = 0.0f;
    float sinRoll;
    float cosRoll;
    float cosPitch;
    float rollRate;
    float pitchRate;
    float yawRate;
    float nextYaw;
    float dt;

    if (!isInitialized)
        return 0;

    if (!input || !isfinite(input->accelX) || !isfinite(input->accelY) || !isfinite(input->accelZ) || !isfinite(input->gyroX) || !isfinite(input->gyroY) || !isfinite(input->gyroZ))
    {
        AttitudeInvalidate();
        return 0;
    }

    if (isSampled)
    {
        elapsed = now - sampleTick;
        if (!elapsed)
            return 0;

        if (elapsed > ATTITUDE_MAX_SAMPLE_MS)
            AttitudeInvalidate();
    }

    attitude.isValid = 0;
    sampleTick = now;
    isSampled = 1;

    sample.accelX = AttitudeMapAxis(input->accelX, input->accelY, input->accelZ, axisMap[0]);
    sample.accelY = AttitudeMapAxis(input->accelX, input->accelY, input->accelZ, axisMap[1]);
    sample.accelZ = AttitudeMapAxis(input->accelX, input->accelY, input->accelZ, axisMap[2]);
    sample.gyroX = AttitudeMapAxis(input->gyroX, input->gyroY, input->gyroZ, axisMap[0]);
    sample.gyroY = AttitudeMapAxis(input->gyroX, input->gyroY, input->gyroZ, axisMap[1]);
    sample.gyroZ = AttitudeMapAxis(input->gyroX, input->gyroY, input->gyroZ, axisMap[2]);

    acceleration = sqrtf(sample.accelX * sample.accelX + sample.accelY * sample.accelY + sample.accelZ * sample.accelZ);
    useReference = isfinite(acceleration) && fabsf(acceleration - ATTITUDE_GRAVITY) <= ATTITUDE_GRAVITY * filterConfig.referenceMaxError;
    accelerationError = fabsf(acceleration - ATTITUDE_GRAVITY) / ATTITUDE_GRAVITY;
    referenceWeight = useReference ? MathClamp(
        (filterConfig.referenceMaxError - accelerationError) /
        (filterConfig.referenceMaxError - filterConfig.referenceFullError), 0.0f, 1.0f) : 0.0f;

    if (!attitude.isCalibrated)
    {
        if (!AttitudeCalibrateSample(&sample, accelerationError))
            return 0;
        isCalibrationSample = 1;
    }

    sample.gyroX -= gyroBias[0];
    sample.gyroY -= gyroBias[1];
    sample.gyroZ -= gyroBias[2];

    rawPitch = atan2f(-sample.accelX, hypotf(sample.accelY, sample.accelZ));
    if (isCalibrationSample)
    {
        accelRoll = atan2f(calibrationAccel[1], calibrationAccel[2]);
        accelPitch = atan2f(-calibrationAccel[0], hypotf(calibrationAccel[1], calibrationAccel[2]));
    }
    else if (useReference)
    {
        accelRoll = atan2f(sample.accelY, sample.accelZ);
        accelPitch = rawPitch;
    }

    nextRoll = rollFilter;
    nextPitch = pitchFilter;
    nextYaw = attitude.yaw;
    if (!rollFilter.isInitialized)
    {
        if ((!isCalibrationSample && !useReference) || fabsf(accelPitch) >= ATTITUDE_MAX_PITCH)
            return 0;

        if (!FComplementaryInit(&nextRoll, filterConfig.complementaryTau, accelRoll) || !FComplementaryInit(&nextPitch, filterConfig.complementaryTau, accelPitch))
            return 0;

        sinRoll = sinf(nextRoll.angle);
        cosRoll = cosf(nextRoll.angle);
        cosPitch = cosf(nextPitch.angle);
        rollRate = sample.gyroX + tanf(nextPitch.angle) * (sinRoll * sample.gyroY + cosRoll * sample.gyroZ);
        pitchRate = cosRoll * sample.gyroY - sinRoll * sample.gyroZ;
        yawRate = (sinRoll * sample.gyroY + cosRoll * sample.gyroZ) / cosPitch;
        if (!isfinite(rollRate) || !isfinite(pitchRate) || !isfinite(yawRate))
        {
            AttitudeInvalidate();
            return 0;
        }
    }
    else
    {
        dt = elapsed * 0.001f;
        sinRoll = sinf(rollFilter.angle);
        cosRoll = cosf(rollFilter.angle);
        cosPitch = cosf(pitchFilter.angle);
        rollRate = sample.gyroX + tanf(pitchFilter.angle) * (sinRoll * sample.gyroY + cosRoll * sample.gyroZ);
        pitchRate = cosRoll * sample.gyroY - sinRoll * sample.gyroZ;
        yawRate = (sinRoll * sample.gyroY + cosRoll * sample.gyroZ) / cosPitch;
        nextYaw = attitude.yaw + yawRate * dt;

        if (!isfinite(yawRate) || !isfinite(nextYaw) || fabsf(pitchFilter.angle + pitchRate * dt) >= ATTITUDE_MAX_PITCH || !FComplementaryUpdate(&nextRoll, accelRoll, rollRate, dt, referenceWeight) || !FComplementaryUpdate(&nextPitch, accelPitch, pitchRate, dt, referenceWeight) || fabsf(nextPitch.angle) >= ATTITUDE_MAX_PITCH)
        {
            AttitudeInvalidate();
            return 0;
        }
    }

    rollFilter = nextRoll;
    pitchFilter = nextPitch;

    if (!kalmanPitchFilter.isInitialized)
        attitude.isKalmanValid = (isCalibrationSample || useReference) && FKalmanInit(&kalmanPitchFilter, accelPitch);
    else
        attitude.isKalmanValid = FKalmanUpdate(&kalmanPitchFilter, accelPitch, pitchRate, elapsed * 0.001f, useReference);
    if (!attitude.isKalmanValid)
        kalmanPitchFilter.isInitialized = 0;

    if (!mahonyFilter.isInitialized)
        attitude.isMahonyValid = (isCalibrationSample || useReference) && FMahonyInit(&mahonyFilter, accelRoll, accelPitch, nextYaw);
    else
    {
        FMahonyInput mahonyInput =
        {
            sample.accelX, sample.accelY, sample.accelZ,
            sample.gyroX, sample.gyroY, sample.gyroZ
        };
        attitude.isMahonyValid = FMahonyUpdate(&mahonyFilter, &mahonyInput, elapsed * 0.001f, referenceWeight);
    }
    if (!attitude.isMahonyValid)
        mahonyFilter.isInitialized = 0;

    attitude.accelX = sample.accelX;
    attitude.accelY = sample.accelY;
    attitude.accelZ = sample.accelZ;
    attitude.gyroX = sample.gyroX;
    attitude.gyroY = sample.gyroY;
    attitude.gyroZ = sample.gyroZ;
    attitude.roll = rollFilter.angle;
    attitude.yaw = nextYaw;
    attitude.rollRate = rollRate;
    attitude.pitchRate = pitchRate;
    attitude.yawRate = yawRate;
    attitude.rawPitch = isfinite(rawPitch) ? rawPitch : 0.0f;
    attitude.compPitch = pitchFilter.angle;
    attitude.kalmanPitch = attitude.isKalmanValid ? kalmanPitchFilter.angle : 0.0f;
    attitude.mahonyRoll = mahonyFilter.roll;
    attitude.mahonyPitch = mahonyFilter.pitch;
    attitude.mahonyYaw = mahonyFilter.yaw;
    attitude.lastTick = now;
    switch (pitchSource)
    {
        case pitchKalman:
            attitude.pitch = attitude.kalmanPitch;
            isPitchValid = attitude.isKalmanValid;
            break;
        case pitchMahony:
            attitude.pitch = attitude.mahonyPitch;
            isPitchValid = attitude.isMahonyValid;
            break;
        default:
            attitude.pitch = attitude.compPitch;
            break;
    }
    attitude.isValid = isPitchValid && fabsf(attitude.pitch) < ATTITUDE_MAX_PITCH;
    return attitude.isValid;
}

PitchSource AttitudeGetPitchSource()
{
    return pitchSource;
}

uint8_t AttitudeSetPitchSource(PitchSource source)
{
    if (!isInitialized || (uint32_t)source > pitchMahony)
        return 0;

    if (source != pitchSource)
    {
        pitchSource = source;
        attitude.isValid = 0;
    }
    return 1;
}

const AttitudeData* AttitudeGet()
{
    return &attitude;
}

AttitudeFilterConfig AttitudeGetFilterConfig()
{
    return filterConfig;
}

uint8_t AttitudeValidateFilterConfig(const AttitudeFilterConfig* config)
{
    return config &&
        isfinite(config->complementaryTau) && config->complementaryTau >= 0.01f && config->complementaryTau <= 5.0f &&
        isfinite(config->qAngle) && config->qAngle >= 1e-8f && config->qAngle <= 0.01f &&
        isfinite(config->qBias) && config->qBias >= 1e-10f && config->qBias <= 1e-4f &&
        isfinite(config->rAngle) && config->rAngle >= 1e-6f && config->rAngle <= 1.0f &&
        isfinite(config->mahonyKp) && config->mahonyKp >= 0.0f && config->mahonyKp <= 20.0f &&
        isfinite(config->mahonyKi) && config->mahonyKi >= 0.0f && config->mahonyKi <= 5.0f &&
        isfinite(config->referenceFullError) && config->referenceFullError >= 0.0f &&
        isfinite(config->referenceMaxError) && config->referenceMaxError >= 0.001f && config->referenceMaxError <= 0.5f &&
        config->referenceFullError < config->referenceMaxError;
}

uint8_t AttitudeSetFilterConfig(const AttitudeFilterConfig* config)
{
    if (!AttitudeValidateFilterConfig(config))
        return 0;

    rollFilter.tau = config->complementaryTau;
    pitchFilter.tau = config->complementaryTau;
    if (config->qAngle != filterConfig.qAngle || config->qBias != filterConfig.qBias || config->rAngle != filterConfig.rAngle)
    {
        kalmanPitchFilter.qAngle = config->qAngle;
        kalmanPitchFilter.qBias = config->qBias;
        kalmanPitchFilter.rAngle = config->rAngle;
        attitude.isKalmanValid = attitude.isValid && FKalmanInit(&kalmanPitchFilter, attitude.pitch);
        attitude.kalmanPitch = attitude.isKalmanValid ? kalmanPitchFilter.angle : 0.0f;
        if (!attitude.isKalmanValid)
            kalmanPitchFilter.isInitialized = 0;
    }
    if (config->mahonyKp != filterConfig.mahonyKp || config->mahonyKi != filterConfig.mahonyKi)
    {
        mahonyFilter.kp = config->mahonyKp;
        mahonyFilter.ki = config->mahonyKi;
        attitude.isMahonyValid = attitude.isValid && FMahonyInit(&mahonyFilter, attitude.roll, attitude.compPitch, attitude.yaw);
        attitude.mahonyRoll = mahonyFilter.roll;
        attitude.mahonyPitch = mahonyFilter.pitch;
        attitude.mahonyYaw = mahonyFilter.yaw;
        if (!attitude.isMahonyValid)
            mahonyFilter.isInitialized = 0;
    }
    filterConfig = *config;
    return 1;
}
