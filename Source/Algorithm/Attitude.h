#pragma once
#include <stdint.h>

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;

    float gyroX;
    float gyroY;
    float gyroZ;
}
AttitudeInput;

typedef enum
{
    pitchComplementary = 0,
    pitchKalman,
    pitchMahony
}
PitchSource;

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;

    float gyroX;
    float gyroY;
    float gyroZ;

    float roll;
    float pitch;
    float sourcePitch;
    float yaw;
    float rollRate;
    float pitchRate;
    float yawRate;

    float rawPitch;
    float compPitch;
    float kalmanPitch;
    uint8_t isKalmanValid;
    float mahonyRoll;
    float mahonyPitch;
    float mahonyYaw;
    uint8_t isMahonyValid;

    uint32_t lastTick;
    uint8_t isCalibrated;
    uint8_t isValid;
}
AttitudeData;

typedef struct
{
    float complementaryTau;
    float qAngle;
    float qBias;
    float rAngle;
    float mahonyKp;
    float mahonyKi;
    float referenceFullError;
    float referenceMaxError;
}
AttitudeFilterConfig;

AttitudeFilterConfig AttitudeGetFilterConfig();
uint8_t AttitudeValidateFilterConfig(const AttitudeFilterConfig* config);
uint8_t AttitudeSetFilterConfig(const AttitudeFilterConfig* config);
PitchSource AttitudeGetPitchSource();
uint8_t AttitudeSetPitchSource(PitchSource source);
void AttitudeInit();
void AttitudeCalibrate();
void AttitudeResetYaw();
uint8_t AttitudeUpdate(const AttitudeInput* input, uint32_t now);
const AttitudeData* AttitudeGet();
