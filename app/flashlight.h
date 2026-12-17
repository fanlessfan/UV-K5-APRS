#ifndef APP_FLASHLIGHT_H
#define APP_FLASHLIGHT_H

#ifdef ENABLE_FLASHLIGHT

#include <stdint.h>

/* Four-mode cycle in every edition (restored 2026-12-17; the F4HWN
 * non-RescueOps build used to compile a plain on/off toggle):
 * OFF -> ON -> BLINK -> SOS -> OFF, one ACTION_FlashLight() call
 * (side-key action) per step. */
enum FlashlightMode_t {
    FLASHLIGHT_OFF = 0,
    FLASHLIGHT_ON,
    FLASHLIGHT_BLINK,
    FLASHLIGHT_SOS
};

extern enum FlashlightMode_t gFlashLightState;
extern volatile uint16_t     gFlashLightBlinkCounter;

void FlashlightTimeSlice(void);
void ACTION_FlashLight(void);

#endif

#endif
