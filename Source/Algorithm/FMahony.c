#include "FMahony.h"
#include "MathUtil.h"

static uint8_t FMahonyConfigValid(const FMahony* filter)
{
    return filter && isfinite(filter->kp) && filter->kp >= 0.0f &&
        isfinite(filter->ki) && filter->ki >= 0.0f;
}

static void FMahonyReadAngles(FMahony* filter)
{
    const float* q = filter->quaternion;

    filter->roll = MathWrapAngle(atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
        1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])));
    filter->pitch = asinf(MathClamp(2.0f * (q[0] * q[2] - q[3] * q[1]), -1.0f, 1.0f));
    filter->yaw = MathWrapAngle(atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
        1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])));
}

uint8_t FMahonyInit(FMahony* filter, float roll, float pitch, float yaw)
{
    float sinRoll;
    float cosRoll;
    float sinPitch;
    float cosPitch;
    float sinYaw;
    float cosYaw;

    if (!FMahonyConfigValid(filter) || !isfinite(roll) || !isfinite(pitch) || !isfinite(yaw))
        return 0;

    sinRoll = sinf(roll * 0.5f);
    cosRoll = cosf(roll * 0.5f);
    sinPitch = sinf(pitch * 0.5f);
    cosPitch = cosf(pitch * 0.5f);
    sinYaw = sinf(yaw * 0.5f);
    cosYaw = cosf(yaw * 0.5f);
    *filter = (FMahony)
    {
        .kp = filter->kp,
        .ki = filter->ki,
        .quaternion =
        {
            cosRoll * cosPitch * cosYaw + sinRoll * sinPitch * sinYaw,
            sinRoll * cosPitch * cosYaw - cosRoll * sinPitch * sinYaw,
            cosRoll * sinPitch * cosYaw + sinRoll * cosPitch * sinYaw,
            cosRoll * cosPitch * sinYaw - sinRoll * sinPitch * cosYaw
        },
        .isInitialized = 1
    };
    FMahonyReadAngles(filter);
    return 1;
}

uint8_t FMahonyReset(FMahony* filter, float roll, float pitch, float yaw)
{
    if (!filter || !filter->isInitialized)
        return 0;

    return FMahonyInit(filter, roll, pitch, yaw);
}

uint8_t FMahonyUpdate(FMahony* filter, const FMahonyInput* input, float dt, float referenceWeight)
{
    FMahony next;
    float gyro[3];
    float error[3] = {0};
    float norm;
    float halfDt;

    if (!FMahonyConfigValid(filter) || !filter->isInitialized || !input ||
        !isfinite(input->gyroX) || !isfinite(input->gyroY) || !isfinite(input->gyroZ) ||
        !isfinite(dt) || dt <= 0.0f || !isfinite(referenceWeight) || referenceWeight < 0.0f || referenceWeight > 1.0f)
        return 0;

    next = *filter;
    gyro[0] = input->gyroX;
    gyro[1] = input->gyroY;
    gyro[2] = input->gyroZ;
    const float* q = filter->quaternion;

    if (referenceWeight > 0.0f)
    {
        if (!isfinite(input->accelX) || !isfinite(input->accelY) || !isfinite(input->accelZ))
            return 0;
        norm = hypotf(hypotf(input->accelX, input->accelY), input->accelZ);
        if (!isfinite(norm) || norm <= 0.0f)
            return 0;

        float accelX = input->accelX / norm;
        float accelY = input->accelY / norm;
        float accelZ = input->accelZ / norm;
        float gravityX = 2.0f * (q[1] * q[3] - q[0] * q[2]);
        float gravityY = 2.0f * (q[0] * q[1] + q[2] * q[3]);
        float gravityZ = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);


        error[0] = referenceWeight * (accelY * gravityZ - accelZ * gravityY);
        error[1] = referenceWeight * (accelZ * gravityX - accelX * gravityZ);
        error[2] = referenceWeight * (accelX * gravityY - accelY * gravityX);
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        next.integral[i] = next.ki > 0.0f ? next.integral[i] + next.ki * error[i] * dt : 0.0f;
        gyro[i] += next.kp * error[i] + next.integral[i];
    }

    halfDt = dt * 0.5f;
    next.quaternion[0] = q[0] + (-q[1] * gyro[0] - q[2] * gyro[1] - q[3] * gyro[2]) * halfDt;
    next.quaternion[1] = q[1] + (q[0] * gyro[0] + q[2] * gyro[2] - q[3] * gyro[1]) * halfDt;
    next.quaternion[2] = q[2] + (q[0] * gyro[1] - q[1] * gyro[2] + q[3] * gyro[0]) * halfDt;
    next.quaternion[3] = q[3] + (q[0] * gyro[2] + q[1] * gyro[1] - q[2] * gyro[0]) * halfDt;
    norm = hypotf(hypotf(next.quaternion[0], next.quaternion[1]),
        hypotf(next.quaternion[2], next.quaternion[3]));
    if (!isfinite(norm) || norm <= 0.0f)
        return 0;

    for (uint8_t i = 0; i < 4; i++)
        next.quaternion[i] /= norm;
    FMahonyReadAngles(&next);
    *filter = next;
    return 1;
}
