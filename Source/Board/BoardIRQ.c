#include "Board.h"
#include "Balance.h"
#include "Indicator.h"
#include "tim.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* handle)
{
    if (handle == &htim6)
        BalanceSafetyTick();
    else if (handle == &htim7)
        IndicatorOnTimer();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnRx(&debugSerial);
    else if (handle == bluetoothSerial.handle)
        SerialOnRx(&bluetoothSerial);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnTx(&debugSerial);
    else if (handle == bluetoothSerial.handle)
        SerialOnTx(&bluetoothSerial);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnError(&debugSerial);
    else if (handle == bluetoothSerial.handle)
        SerialOnError(&bluetoothSerial);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* handle)
{
    if (mpu6050.bus && handle == mpu6050.bus->handle)
        MPU6050OnRx(&mpu6050);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* handle)
{
    if (mpu6050.bus && handle == mpu6050.bus->handle)
        MPU6050OnError(&mpu6050);
}
