/* APRS MSG for UV-K5 V1: directed APRS messenger, resident modal screen.
 * Port of the UV-K1 APRS CFG + APRS MSG overlay apps (fanlessfan/uv-k1-aprs-msg)
 * merged into one resident screen. Apache License 2.0. */
#ifndef APP_APRSMSG_H
#define APP_APRSMSG_H
#include <stdbool.h>

void APP_RunAprsMsg(void);
/* Mode menu / demod cycle selected APRS: remember previous mode,
 * open screen from main loop. APRS mode is transient, never stored. */
void APP_RequestAprsMsg(unsigned prevModulation);
bool APP_AprsMsgPending(void);

#endif
