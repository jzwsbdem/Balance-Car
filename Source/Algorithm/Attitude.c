#include "Attitude.h"
#include "FComplementary.h"
#include <math.h>

#define ATTITUDE_GRAVITY 9.80665f
#define ATTITUDE_TAU 0.5f
#define ATTITUDE_MAX_PITCH 1.3962634016f
#define ATTITUDE_MAX_GYRO_BIAS 0.15f
#define ATTITUDE_GYRO_TOLERANCE 0.02f
#define ATTITUDE_ACCEL_TOLERANCE 0.2f

#define ATTITUDE_CALIBRATION_SAMPLES 200U
#define ATTITUDE_MAX_SAMPLE_MS 30U

static const int8_t axisMap[3] = { 1, 2, 3 };
static AttitudeData attitude;
static FComplementary rollFilter;
static FComplementary pitchFilter;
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
    rollFilter.isInitialized = 0;
    pitchFilter.isInitialized = 0;
    calibrationCount = 0;
    isSampled = 0;
}

static uint8_t AttitudeCalibrateSample(const AttitudeInput* sample, uint8_t useReference)
{
    float gyro[3] = { sample->gyroX, sample->gyroY, sample->gyroZ };
    float accel[3] = { sample->accelX, sample->accelY, sample->accelZ };
    uint8_t i;

    if (!useReference)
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

    for (i = 0; i < 3; i++)
        gyroBias[i] = gyroMean[i];

    attitude.isCalibrated = 1;
    return 1;
}

void AttitudeInit()
{
    isInitialized = 1;
    AttitudeCalibrate();
}

void AttitudeCalibrate()
{
    uint8_t i;

    attitude = (AttitudeData){0};
    rollFilter = (FComplementary){0};
    pitchFilter = (FComplementary){0};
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

uint8_t AttitudeUpdate(const AttitudeInput* input, uint32_t now)
{
    AttitudeInput sample;
    FComplementary nextRoll;
    FComplementary nextPitch;
    uint32_t elapsed = 0;
    uint8_t useReference;
    float acceleration;
    float accelRoll = 0.0f;
    float accelPitch = 0.0f;
    float sinRoll;
    float cosRoll;
    float rollRate;
    float pitchRate;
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
    useReference = isfinite(acceleration) && fabsf(acceleration - ATTITUDE_GRAVITY) <= ATTITUDE_GRAVITY * 0.1f;

    if (!attitude.isCalibrated && !AttitudeCalibrateSample(&sample, useReference))
        return 0;

    sample.gyroX -= gyroBias[0];
    sample.gyroY -= gyroBias[1];
    sample.gyroZ -= gyroBias[2];

    if (useReference)
    {
        accelRoll = atan2f(sample.accelY, sample.accelZ);
        accelPitch = atan2f(-sample.accelX, hypotf(sample.accelY, sample.accelZ));
    }

    nextRoll = rollFilter;
    nextPitch = pitchFilter;
    if (!rollFilter.isInitialized)
    {
        if (!useReference || fabsf(accelPitch) >= ATTITUDE_MAX_PITCH)
            return 0;

        if (!FComplementaryInit(&nextRoll, ATTITUDE_TAU, accelRoll) || !FComplementaryInit(&nextPitch, ATTITUDE_TAU, accelPitch))
            return 0;
    }
    else
    {
        dt = elapsed * 0.001f;
        sinRoll = sinf(rollFilter.angle);
        cosRoll = cosf(rollFilter.angle);
        rollRate = sample.gyroX + tanf(pitchFilter.angle) * (sinRoll * sample.gyroY + cosRoll * sample.gyroZ);
        pitchRate = cosRoll * sample.gyroY - sinRoll * sample.gyroZ;

        if (fabsf(pitchFilter.angle + pitchRate * dt) >= ATTITUDE_MAX_PITCH || !FComplementaryUpdate(&nextRoll, accelRoll, rollRate, dt, useReference) || !FComplementaryUpdate(&nextPitch, accelPitch, pitchRate, dt, useReference) || fabsf(nextPitch.angle) >= ATTITUDE_MAX_PITCH)
        {
            AttitudeInvalidate();
            return 0;
        }
    }

    rollFilter = nextRoll;
    pitchFilter = nextPitch;
    attitude.accelX = sample.accelX;
    attitude.accelY = sample.accelY;
    attitude.accelZ = sample.accelZ;
    attitude.gyroX = sample.gyroX;
    attitude.gyroY = sample.gyroY;
    attitude.gyroZ = sample.gyroZ;
    attitude.roll = rollFilter.angle;
    attitude.pitch = pitchFilter.angle;
    attitude.lastTick = now;
    attitude.isValid = 1;
    return 1;
}

const AttitudeData* AttitudeGet()
{
    return &attitude;
}
