#include "Motor.h"

static uint8_t MotorValid(const Motor* motor)
{
    return motor && motor->pwm && motor->in1Port && motor->in1Pin &&
           motor->in2Port && motor->in2Pin;
}

static void MotorSetDirection(const Motor* motor, GPIO_PinState in1, GPIO_PinState in2)
{
    HAL_GPIO_WritePin(motor->in1Port, motor->in1Pin, in1);
    HAL_GPIO_WritePin(motor->in2Port, motor->in2Pin, in2);
}

uint8_t MotorInit(const Motor* motor)
{
    if (!MotorValid(motor) || !PWMInit(motor->pwm))
        return 0;

    MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_RESET);

    return 1;
}

uint8_t MotorStart(const Motor* motor)
{
    if (!MotorValid(motor))
        return 0;

    if (motor->pwm->started)
        return 1;

    MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_RESET);

    return PWMStart(motor->pwm);
}

uint8_t MotorDisable(const Motor* motor)
{
    uint8_t result;

    if (!MotorValid(motor))
        return 0;

    result = PWMStop(motor->pwm);
    MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_RESET);

    return result;
}

uint8_t MotorBrake(const Motor* motor)
{
    if (!MotorValid(motor) || !PWMSetCompare(motor->pwm, 0))
        return 0;

    MotorSetDirection(motor, GPIO_PIN_SET, GPIO_PIN_SET);

    return 1;
}

uint8_t MotorStop(const Motor* motor)
{
    return MotorBrake(motor);
}

uint8_t MotorCoast(const Motor* motor)
{
    if (!MotorValid(motor) || !motor->pwm->started || !PWMSetCompare(motor->pwm, 0))
        return 0;

    MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_RESET);

    return PWMSetCompare(motor->pwm, PWMGetPeriod(motor->pwm));
}

uint8_t MotorSetSpeed(const Motor* motor, int16_t speed)
{
    uint32_t compare;

    if (!MotorValid(motor) || !motor->pwm->initialized || !motor->pwm->started)
        return 0;

    if (speed > 100)
        speed = 100;
    else if (speed < -100)
        speed = -100;

    if (!speed)
        return MotorStop(motor);

    if (motor->invertDir)
        speed = -speed;

    if (!PWMSetCompare(motor->pwm, 0))
        return 0;

    if (speed > 0)
        MotorSetDirection(motor, GPIO_PIN_SET, GPIO_PIN_RESET);
    else
        MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_SET);

    compare = PWMGetPeriod(motor->pwm) * (uint32_t)(speed > 0 ? speed : -speed) / 100U;

    return PWMSetCompare(motor->pwm, compare);
}
