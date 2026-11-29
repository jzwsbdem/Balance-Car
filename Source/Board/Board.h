#pragma once
#include "LED.h"
#include "Key.h"
#include "OLED.h"
#include "Serial.h"
#include "Motor.h"
#include "Encoder.h"

extern const OLED oled;
extern const LED led1;
extern const LED led2;
extern Key key1;
extern Key key2;
extern Key key3;
extern Key key4;
extern Serial debugSerial;
extern const Motor motorLeft;
extern const Motor motorRight;
extern Encoder encoderLeft;
extern Encoder encoderRight;

void BoardInit();
void BoardProcess();
