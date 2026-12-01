#include "DigitalOut.h"
#include "Critical.h"

void DigitalOutInit(const DigitalOut* device)
{
    DigitalOutSet(device, 0);
}

void DigitalOutSet(const DigitalOut* device, uint8_t isOn)
{
    if (!device || !device->port || !device->pin)
        return;

    HAL_GPIO_WritePin(device->port, device->pin, (!!isOn == !!device->isActiveHigh) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void DigitalOutReverse(const DigitalOut* device)
{
    uint32_t primask;

    if (!device || !device->port || !device->pin)
        return;

    primask = CriticalEnter();
    HAL_GPIO_TogglePin(device->port, device->pin);
    CriticalExit(primask);
}
