/* Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

#include <string.h>

#include "driver/eeprom.h"
#include "driver/st7565.h"
#include "external/printf/printf.h"
#include "helper/battery.h"
#include "settings.h"
#include "misc.h"
#include "ui/helper.h"
#include "ui/welcome.h"
#include "ui/status.h"
#include "version.h"
#include "bitmaps.h"

#ifdef ENABLE_FEAT_F4HWN_SCREENSHOT
    #include "screenshot.h"
#endif

void UI_DisplayReleaseKeys(void)
{
    memset(gStatusLine,  0, sizeof(gStatusLine));
#if defined(ENABLE_FEAT_F4HWN_CTR) || defined(ENABLE_FEAT_F4HWN_INV)
        ST7565_ContrastAndInv();
#endif
    UI_DisplayClear();

    UI_PrintString("RELEASE", 0, 127, 1, 10);
    UI_PrintString("ALL KEYS", 0, 127, 3, 10);

    ST7565_BlitStatusLine();  // blank status line
    ST7565_BlitFullScreen();
}

#ifdef ENABLE_FEAT_F4HWN
/* Design A (Fei pick 2026-12-17): aprs.world-style A-frame antenna
 * with concentric waves, 28x21 px, row bitmasks MSB = leftmost.
 * No F4HWN credit on screen -- that lives in the README. */
static const uint32_t WelcomeIcon[21] = {
    0x0007FC00, 0x001C0700, 0x006000C0, 0x00C3F860, 0x010E0E10,
    0x03180318, 0x02200088, 0x046060C4, 0x0440F044, 0x0440F044,
    0x00019800, 0x00019800, 0x00030C00, 0x00030C00, 0x00060600,
    0x00064600, 0x000CE300, 0x000DF300, 0x0018E180, 0x00184180,
    0x003000C0,
};

static void UI_DisplayWelcomeDesign(void)
{
    /* Icon y 0..20, big K5-APRS pages 3..4, rule + diamond y 43,
     * spaced version page 6. Framebuffer is 7 pages (56 px). */
    for (unsigned int y = 0; y < 21; y++)
        for (unsigned int x = 0; x < 28; x++)
            if (WelcomeIcon[y] & (1u << (27 - x)))
                PutPixel((uint8_t)(50 + x), (uint8_t)y, true);

    UI_PrintString("K5-APRS", 0, 127, 3, 8);

    for (unsigned int x = 17; x <= 110; x++)
        if (x < 61 || x > 66)
            PutPixel((uint8_t)x, 43, true);
    PutPixel(64, 41, true);
    PutPixel(63, 42, true); PutPixel(64, 42, true); PutPixel(65, 42, true);
    PutPixel(62, 43, true); PutPixel(63, 43, true); PutPixel(64, 43, true);
    PutPixel(65, 43, true); PutPixel(66, 43, true);
    PutPixel(63, 44, true); PutPixel(64, 44, true); PutPixel(65, 44, true);
    PutPixel(64, 45, true);

    UI_PrintStringSmallNormal("v 1 . 0", 0, 127, 6);
}
#endif

void UI_DisplayWelcome(void)
{
#ifndef ENABLE_FEAT_F4HWN
    char WelcomeString0[16];
    char WelcomeString1[16];
    char WelcomeString2[16];
#endif

    memset(gStatusLine,  0, sizeof(gStatusLine));

#if defined(ENABLE_FEAT_F4HWN_CTR) || defined(ENABLE_FEAT_F4HWN_INV)
        ST7565_ContrastAndInv();
#endif
    UI_DisplayClear();

#ifdef ENABLE_FEAT_F4HWN
    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();

    if (gEeprom.POWER_ON_DISPLAY_MODE == POWER_ON_DISPLAY_MODE_NONE || gEeprom.POWER_ON_DISPLAY_MODE == POWER_ON_DISPLAY_MODE_SOUND) {
        ST7565_FillScreen(0x00);
    } else {
        /* Design A replaces the custom-message/voltage welcome
         * text in every non-blank POnMsg mode. */
        UI_DisplayWelcomeDesign();
        ST7565_BlitFullScreen();
        #ifdef ENABLE_FEAT_F4HWN_SCREENSHOT
            getScreenShot(true);
        #endif
    }
#else
    if (gEeprom.POWER_ON_DISPLAY_MODE == POWER_ON_DISPLAY_MODE_NONE || gEeprom.POWER_ON_DISPLAY_MODE_FULL_SCREEN) {
        ST7565_FillScreen(0xFF);
    } else {
        memset(WelcomeString0, 0, sizeof(WelcomeString0));
        memset(WelcomeString1, 0, sizeof(WelcomeString1));

        EEPROM_ReadBuffer(0x0EB0, WelcomeString0, 16);
        EEPROM_ReadBuffer(0x0EC0, WelcomeString1, 16);

        sprintf(WelcomeString2, "%u.%02uV %u%%",
                gBatteryVoltageAverage / 100,
                gBatteryVoltageAverage % 100,
                BATTERY_VoltsToPercent(gBatteryVoltageAverage));

        if (gEeprom.POWER_ON_DISPLAY_MODE == POWER_ON_DISPLAY_MODE_VOLTAGE)
        {
            strcpy(WelcomeString0, "VOLTAGE");
            strcpy(WelcomeString1, WelcomeString2);
        }
        else if(gEeprom.POWER_ON_DISPLAY_MODE == POWER_ON_DISPLAY_MODE_MESSAGE)
        {
            if(strlen(WelcomeString0) == 0)
                strcpy(WelcomeString0, "WELCOME");
            if(strlen(WelcomeString1) == 0)
                strcpy(WelcomeString1, "BIENVENUE");
        }

        UI_PrintString(WelcomeString0, 0, 127, 0, 10);
        UI_PrintString(WelcomeString1, 0, 127, 2, 10);
        UI_PrintStringSmallNormal(Version, 0, 127, 6);
        ST7565_BlitFullScreen();
    }
#endif
}
