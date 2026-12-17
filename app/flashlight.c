#ifdef ENABLE_FLASHLIGHT

#include "driver/gpio.h"
#include "bsp/dp32g030/gpio.h"

#include "flashlight.h"

/* White LED on GPIOC pin 3, separate from the BK4819 red/green
 * LEDs, so no arbitration with APRS TX/RX/unread indication.
 * Plain on/off toggle; no blink/SOS timing to step, so nothing
 * runs in the 10 ms slice or the APRS modal loops. */
bool gFlashLightOn;

void ACTION_FlashLight(void)
{
    gFlashLightOn = !gFlashLightOn;
    if (gFlashLightOn)
        GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
    else
        GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
}
#endif
