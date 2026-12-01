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
/* Disable drive commands/PWM; this does not control the shared STBY pin. */
uint8_t MotorDisable(const Motor* motor);
/* Signed duty in percent: -100.0 to 100.0; zero applies short brake. */
uint8_t MotorSetDuty(const Motor* motor, float duty);
/* Stop is an alias for short brake; Coast is high impedance with PWM running. */
uint8_t MotorStop(const Motor* motor);
uint8_t MotorBrake(const Motor* motor);
uint8_t MotorCoast(const Motor* motor);
