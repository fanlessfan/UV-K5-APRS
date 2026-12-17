/* APRS MSG for UV-K5 V1: directed APRS messenger, integrated mode.
 * Port of the UV-K1 APRS CFG + APRS MSG overlay apps (fanlessfan/uv-k1-aprs-msg).
 * Apache License 2.0. */
#ifndef APP_APRSMSG_H
#define APP_APRSMSG_H
#include <stdbool.h>
#include <stdint.h>

/* APRS is a Mode (FM/APRS; AM/USB removed): entering it keeps the normal main
 * screen (top = frequency/VFO, mode indicator APRS, bottom = APRS
 * info) and runs RX as a background task in the main loop. Config
 * lives in the main MENU (ApOwn/ApDst/ApPath/ApLvl/ApTwst/ApNum/ApMsg).
 * APRS mode persists across reboot (profile pad byte, never stored
 * to channel EEPROM) until Mode is changed away in MENU. */
void APP_RequestAprsMsg(unsigned prevModulation);
void APP_AprsBootCheck(void);       /* queue APRS entry if persisted */
void APP_RunAprsMsg(void);          /* pending enter / text edit */
bool APP_AprsActive(void);
void APP_AprsExit(void);            /* restore previous mode/RF state */
void APP_AprsTask(void);            /* 10 ms main-loop task */
void APP_AprsIrqBits(uint16_t raw); /* FSK bits from CheckRadioInterrupts */
bool APP_AprsPtt(void);             /* true: PTT consumed (APRS send, or
                                       exit broadcast FM without sending) */
void APP_AprsReconfigure(void);     /* after VFO retune/reconfigure */
bool APP_AprsInboxKey(unsigned key);/* key6 inbox list, UP/DOWN, EXIT */
void APP_AprsDrawBottom(void);      /* main-screen pages 3-6 */
void APP_AprsDrawSignal(void);      /* page 6 signal line only;
                                       caller blits (500 ms slice) */
void APP_AprsEotTone(uint16_t freq);/* one SetEOT tone, APRS RX-safe */

/* menu config ids */
enum { AM_CFG_OWN = 0, AM_CFG_DST, AM_CFG_PATH, AM_CFG_LEVEL,
       AM_CFG_TWIST, AM_CFG_NUM, AM_CFG_MSG };
int  APP_AprsCfgGet(uint8_t id);
void APP_AprsCfgSet(uint8_t id, int value);
void APP_AprsCfgText(uint8_t id, char *buf);   /* buf >= 20 */
void APP_AprsCfgEdit(uint8_t id);              /* text items */
const char *APP_AprsPathName(uint8_t path);

#endif
