#ifndef APP_FLASHLIGHT_H
#define APP_FLASHLIGHT_H

#ifdef ENABLE_FLASHLIGHT

#include <stdbool.h>

/* Plain on/off toggle (Fei 2026-12-17: blink/SOS removed to save
 * space and keep it simple). One ACTION_FlashLight() call
 * (side-key action) flips the white LED. */
extern bool gFlashLightOn;

void ACTION_FlashLight(void);

#endif

#endif
