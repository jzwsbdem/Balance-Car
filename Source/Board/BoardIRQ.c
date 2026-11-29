#include "Board.h"

/* CubeMX keeps IRQ handlers; HAL weak callbacks are routed here. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnRx(&debugSerial);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnTx(&debugSerial);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* handle)
{
    if (handle == debugSerial.handle)
        SerialOnError(&debugSerial);
}
