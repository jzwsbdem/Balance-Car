#pragma once
#include "PWM.h"

typedef struct
{
    PWM* pwm;
    GPIO_TypeDef* in1Port;
    uint16_t in1Pin;
    GPIO_TypeDef* in2Port;
    uint16_t in2Pin;
    uint8_t invertDir;
}
Motor;

uint8_t MotorInit(const Motor* motor);
uint8_t MotorStart(const Motor* motor);
uint8_t MotorDisable(const Motor* motor);
uint8_t MotorSetSpeed(const Motor* motor, int16_t speed);
uint8_t MotorStop(const Motor* motor);
uint8_t MotorBrake(const Motor* motor);
uint8_t MotorCoast(const Motor* motor);
