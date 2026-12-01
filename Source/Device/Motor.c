#include "Motor.h"
#include <math.h>

static uint8_t MotorValid(const Motor* motor)
{
    return motor && motor->pwm && motor->in1Port && motor->in1Pin && motor->in2Port && motor->in2Pin;
}

static uint8_t MotorSetDirection(const Motor* motor, GPIO_PinState in1, GPIO_PinState in2)
{
    uint8_t currentIn1 = (motor->in1Port->ODR & motor->in1Pin) != 0;
    uint8_t currentIn2 = (motor->in2Port->ODR & motor->in2Pin) != 0;

    if (currentIn1 == (in1 == GPIO_PIN_SET) && currentIn2 == (in2 == GPIO_PIN_SET))
        return 1;

    /* Zero must reach the active compare before changing bridge direction. */
    if (!PWMClear(motor->pwm))
        return 0;

    HAL_GPIO_WritePin(motor->in1Port, motor->in1Pin, in1);
    HAL_GPIO_WritePin(motor->in2Port, motor->in2Pin, in2);
    return 1;
}

uint8_t MotorInit(const Motor* motor)
{
    if (!MotorValid(motor) || !PWMInit(motor->pwm))
        return 0;

    return MotorSetDirection(motor, GPIO_PIN_SET, GPIO_PIN_SET);
}

uint8_t MotorStart(const Motor* motor)
{
    if (!MotorValid(motor))
        return 0;

    if (motor->pwm->started)
        return 1;

    if (!MotorSetDirection(motor, GPIO_PIN_SET, GPIO_PIN_SET))
        return 0;

    return PWMStart(motor->pwm);
}

uint8_t MotorDisable(const Motor* motor)
{
    if (!MotorBrake(motor))
        return 0;

    return PWMStop(motor->pwm);
}

uint8_t MotorBrake(const Motor* motor)
{
    if (!MotorValid(motor) || !PWMClear(motor->pwm))
        return 0;

    return MotorSetDirection(motor, GPIO_PIN_SET, GPIO_PIN_SET);
}

uint8_t MotorStop(const Motor* motor)
{
    return MotorBrake(motor);
}

uint8_t MotorCoast(const Motor* motor)
{
    if (!MotorValid(motor) || !motor->pwm->started)
        return 0;

    if (!MotorSetDirection(motor, GPIO_PIN_RESET, GPIO_PIN_RESET))
        return 0;

    return PWMSetCompare(motor->pwm, PWMGetPeriod(motor->pwm));
}

uint8_t MotorSetDuty(const Motor* motor, float duty)
{
    uint32_t compare;

    if (!MotorValid(motor) || !motor->pwm->initialized || !motor->pwm->started || !isfinite(duty))
        return 0;

    if (duty > 100.0f)
        duty = 100.0f;
    else if (duty < -100.0f)
        duty = -100.0f;

    if (duty == 0.0f)
        return MotorStop(motor);

    if (motor->invertDir)
        duty = -duty;

    if (!MotorSetDirection(motor, duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET, duty > 0 ? GPIO_PIN_RESET : GPIO_PIN_SET))
        return 0;

    compare = (uint32_t)((float)PWMGetPeriod(motor->pwm) * fabsf(duty) / 100.0f + 0.5f);
    return PWMSetCompare(motor->pwm, compare);
}
