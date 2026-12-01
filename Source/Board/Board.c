#include "Board.h"
#include "main.h"
#include "usart.h"
#include "tim.h"
#include "Timer.h"
#include "Delay.h"
#include "Scheduler.h"

Serial debugSerial;

const OLED oled = { &oledI2C, 0x3C };
static const I2CBus oledI2C = 
{ 
    .sclPort = OLED_SCL_GPIO_Port, 
    .sclPin = OLED_SCL_Pin, 
    .sdaPort = OLED_SDA_GPIO_Port, 
    .sdaPin = OLED_SDA_Pin, 
    .delayUs = 1 
};

static PWM motorLeftPWM = { .handle = &htim8, .channel = TIM_CHANNEL_3 };
static PWM motorRightPWM = { .handle = &htim4, .channel = TIM_CHANNEL_3 };

const Motor motorLeft =
{
    .pwm = &motorLeftPWM,
    .in1Port = MOTOR_A_IN1_GPIO_Port,
    .in1Pin = MOTOR_A_IN1_Pin,
    .in2Port = MOTOR_A_IN2_GPIO_Port,
    .in2Pin = MOTOR_A_IN2_Pin,
    .invertDir = 0
};

const Motor motorRight =
{
    .pwm = &motorRightPWM,
    .in1Port = MOTOR_B_IN1_GPIO_Port,
    .in1Pin = MOTOR_B_IN1_Pin,
    .in2Port = MOTOR_B_IN2_GPIO_Port,
    .in2Pin = MOTOR_B_IN2_Pin,
    .invertDir = 0
};

const LED led1 = { CAR_LED1_GPIO_Port, CAR_LED1_Pin, 0 };
const LED led2 = { CAR_LED2_GPIO_Port, CAR_LED2_Pin, 0 };

Key key1 = { KEY1_GPIO_Port, KEY1_Pin, 0 };
Key key2 = { KEY2_GPIO_Port, KEY2_Pin, 0 };
Key key3 = { KEY3_GPIO_Port, KEY3_Pin, 0 };
Key key4 = { KEY4_GPIO_Port, KEY4_Pin, 0 };

void BoardInit()
{
    TimerInit();
    DelayInit();
    SchedulerInit();

    /* Configure only; PWM remains stopped until the control layer starts it. */
    if (!MotorInit(&motorLeft) || !MotorInit(&motorRight))
        Error_Handler();

    LEDInit(&led1);
    LEDInit(&led2);
    KeyInit(&key1);
    KeyInit(&key2);
    KeyInit(&key3);
    KeyInit(&key4);
    OLEDInit(&oled);
}

void BoardProcess()
{

}
