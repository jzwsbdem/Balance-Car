#pragma once
#include "LED.h"
#include "Key.h"
#include "OLED.h"
#include "Serial.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"

extern Serial debugSerial;
extern MPU6050 mpu6050;
extern const OLED oled;
extern const Motor motorLeft;
extern const Motor motorRight;
extern Encoder encoderLeft;
extern Encoder encoderRight;
extern const LED led1;
extern const LED led2;
extern Key key1;
extern Key key2;
extern Key key3;
extern Key key4;

void BoardInit();
void BoardProcess();
