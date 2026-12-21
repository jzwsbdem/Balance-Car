#include "Board.h"
#include "Reporter.h"
#include "main.h"
#include "usart.h"
#include "tim.h"
#include "i2c.h"
#include "Timer.h"
#include "Delay.h"
#include "Scheduler.h"

static BoardHardwareStatus hardwareStatus;

#pragma region SERIAL
Serial debugSerial = { .handle = &huart1 };
Serial bluetoothSerial = { .handle = &huart2 };
Bluetooth bluetooth = { .serial = &bluetoothSerial };
#pragma endregion

#pragma region MPU6050
static const I2CBus mpuI2C = { .handle = &hi2c2, .timeoutMs = 3 };
MPU6050 mpu6050 = { .bus = &mpuI2C, .address = 0x68 };
#pragma endregion

#pragma region GREYSCALE
static const I2CBus trackI2C =
{
    .sclPort = TRACK_SCL_GPIO_Port,
    .sclPin = TRACK_SCL_Pin,
    .sdaPort = TRACK_SDA_GPIO_Port,
    .sdaPin = TRACK_SDA_Pin,
    .delayUs = 10
};
Greyscale greyscale = { .bus = &trackI2C, .address = 0x4C };
#pragma endregion

#pragma region OLED
static const I2CBus oledI2C =
{
    .sclPort = OLED_SCL_GPIO_Port,
    .sclPin = OLED_SCL_Pin,
    .sdaPort = OLED_SDA_GPIO_Port,
    .sdaPin = OLED_SDA_Pin,
    .delayUs = 1
};
const OLED oled = { &oledI2C, 0x3C };
#pragma endregion

#pragma region MOTOR
static PWM motorLeftPWM = { .handle = &htim8, .channel = TIM_CHANNEL_3 };
static PWM motorRightPWM = { .handle = &htim4, .channel = TIM_CHANNEL_3 };

const Motor motorLeft =
{
    .pwm = &motorLeftPWM,
    .in1Port = MOTOR_A_IN1_GPIO_Port,
    .in1Pin = MOTOR_A_IN1_Pin,
    .in2Port = MOTOR_A_IN2_GPIO_Port,
    .in2Pin = MOTOR_A_IN2_Pin,
    .isDirInverted = 0
};

const Motor motorRight =
{
    .pwm = &motorRightPWM,
    .in1Port = MOTOR_B_IN1_GPIO_Port,
    .in1Pin = MOTOR_B_IN1_Pin,
    .in2Port = MOTOR_B_IN2_GPIO_Port,
    .in2Pin = MOTOR_B_IN2_Pin,
    .isDirInverted = 1
};
#pragma endregion

#pragma region ENCODER
Encoder encoderLeft =
{
    .handle = &htim3,
    .countsPerRev = 13.0f * 4.0f * 20.409f,
    .isDirInverted = 1
};

Encoder encoderRight =
{
    .handle = &htim1,
    .countsPerRev = 13.0f * 4.0f * 20.409f,
    .isDirInverted = 1
};
#pragma endregion

#pragma region LED
const LED led1 = { CAR_LED1_GPIO_Port, CAR_LED1_Pin, 0 };
const LED led2 = { CAR_LED2_GPIO_Port, CAR_LED2_Pin, 0 };
#pragma endregion

#pragma region BUZZER
const Buzzer buzzer = { BUZZER_GPIO_Port, BUZZER_Pin, 0 };
#pragma endregion

#pragma region KEY
Key key1 = { KEY1_GPIO_Port, KEY1_Pin, 0 };
Key key2 = { KEY2_GPIO_Port, KEY2_Pin, 0 };
Key key3 = { KEY3_GPIO_Port, KEY3_Pin, 0 };
Key key4 = { KEY4_GPIO_Port, KEY4_Pin, 0 };
#pragma endregion

void BoardInit()
{
    hardwareStatus = (BoardHardwareStatus){0};

    TimerInit();
    DelayInit();
    SchedulerInit();

    LEDInit(&led1);
    LEDInit(&led2);
    BuzzerInit(&buzzer);

    hardwareStatus.key1Flag = KeyInit(&key1);
    hardwareStatus.key2Flag = KeyInit(&key2);
    hardwareStatus.key3Flag = KeyInit(&key3);
    hardwareStatus.key4Flag = KeyInit(&key4);

    hardwareStatus.oledFlag = OLEDInit(&oled);

    SerialInit(&debugSerial);
    SerialInit(&bluetoothSerial);
    BluetoothInit(&bluetooth);
}

static void BoardReportInit(uint8_t isReady, ReporterObject object)
{
    if (isReady)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotSystem, .detail = (uint8_t)object };
    ReporterSetSnapshot(reporterSystem, ERR_SYS_HARDWARE_INIT, &snapshot);
}

uint8_t BoardMotionInit()
{
    hardwareStatus.motorLeftFlag = MotorInit(&motorLeft);
    hardwareStatus.motorRightFlag = MotorInit(&motorRight);
    hardwareStatus.encoderLeftFlag = EncoderInit(&encoderLeft) && EncoderStart(&encoderLeft);
    hardwareStatus.encoderRightFlag = EncoderInit(&encoderRight) && EncoderStart(&encoderRight);
    MPU6050Init(&mpu6050);
    hardwareStatus.greyscaleFlag = GreyscaleInit(&greyscale);

    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
        return 0;
    BoardReportInit(hardwareStatus.motorLeftFlag, reporterObjectMotorLeft);
    BoardReportInit(hardwareStatus.motorRightFlag, reporterObjectMotorRight);
    BoardReportInit(hardwareStatus.encoderLeftFlag, reporterObjectEncoderLeft);
    BoardReportInit(hardwareStatus.encoderRightFlag, reporterObjectEncoderRight);
    BoardReportInit(mpu6050.isInitialized, reporterObjectImu);
    return 1;
}

void BoardProcess()
{
    SerialPoll(&debugSerial);
    SerialPoll(&bluetoothSerial);
}

void BoardMotionEmergencyStop()
{

    TIM8->CCER &= ~TIM_CCER_CC3E;
    TIM8->BDTR &= ~TIM_BDTR_MOE;
    TIM4->CCER &= ~TIM_CCER_CC3E;
    motorLeft.in1Port->BSRR = motorLeft.in1Pin;
    motorLeft.in2Port->BSRR = motorLeft.in2Pin;
    motorRight.in1Port->BSRR = motorRight.in1Pin;
    motorRight.in2Port->BSRR = motorRight.in2Pin;
}

const BoardHardwareStatus* BoardGetHardwareStatus()
{
    hardwareStatus.mpu6050Flag = mpu6050.isInitialized;
    return &hardwareStatus;
}
