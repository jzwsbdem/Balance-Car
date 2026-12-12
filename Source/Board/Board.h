#pragma once
#include "LED.h"
#include "Buzzer.h"
#include "Key.h"
#include "OLED.h"
#include "Serial.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Greyscale.h"
#include "Bluetooth.h"

typedef struct
{
    uint8_t oledFlag;
    uint8_t mpu6050Flag;
    uint8_t motorLeftFlag;
    uint8_t motorRightFlag;
    uint8_t encoderLeftFlag;
    uint8_t encoderRightFlag;
    uint8_t key1Flag;
    uint8_t key2Flag;
    uint8_t key3Flag;
    uint8_t key4Flag;
    uint8_t greyscaleFlag;
}
BoardHardwareStatus;

extern Serial debugSerial;
extern Serial bluetoothSerial;
extern Bluetooth bluetooth;
extern MPU6050 mpu6050;
extern Greyscale greyscale;
extern const OLED oled;
extern const Motor motorLeft;
extern const Motor motorRight;
extern Encoder encoderLeft;
extern Encoder encoderRight;
extern const LED led1;
extern const LED led2;
extern const Buzzer buzzer;
extern Key key1;
extern Key key2;
extern Key key3;
extern Key key4;

void BoardInit();
uint8_t BoardMotionInit();
void BoardMotionEmergencyStop();
void BoardProcess();
const BoardHardwareStatus* BoardGetHardwareStatus();
