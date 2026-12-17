/* APRS MSG - directed APRS messenger for the Quansheng UV-K5 V1.
 *
 * A resident port of the two UV-K1 overlay apps APRS CFG + APRS MSG
 * v1.0 (github.com/fanlessfan/uv-k1-aprs-msg), integrated as a Mode
 * like FM/AM/USB: main screen stays (top = TX VFO, indicator APRS,
 * bottom = APRS info), config in MENU (ApOwn/ApDst/ApPath/ApLvl/
 * ApTwst/ApNum/ApMsg), RX as a background main-loop task, PTT sends,
 * EXIT restores the previous mode. Listens on the TX VFO frequency.
 *
 * Behaviour, as on the K1: send a directed APRS message
 * (OWN-SSID>APZK5,path::DEST-SSID :text{NN) to one station, listen for
 * ackNN/rejNN (trailing spaces/CR/LF trimmed - Kenwood radios append a
 * CR after the ack), retry the same frame/number every 30 s, hard cap
 * four transmissions per send. A message addressed to the own callsign
 * (exact SSID, or no SSID) is shown in the inbox and, when numbered,
 * auto-acked once the channel settles; the same sender+number is acked
 * at most once a minute and auto-acks are rate limited to one per 10 s
 * (deferred, not dropped). Own frames heard back are ignored. Invalid
 * profile or empty Own never transmits. ApDst empty = broadcast:
 * PTT/compose sends unnumbered to addressee ALL, single TX, no ack
 * wait/retry, status "bcast sent"; a received ALL message goes to
 * the inbox with the usual alert but is never auto-acked/rejected
 * (Fei 2026-12-17). LEDs: red solid = TX, green
 * = carrier-qualified RX capture or SetEOT blink phase only (noise
 * sync alone never lights it; am_step arbitrates + resyncs both
 * LEDs), red slow flash (200 ms / 2 s) = unread inbox
 * message (Fei 2026-12-17, superseding red=TX-only); TX and green
 * override the flash, and the flash stops when all messages are read.
 *
 * Modem, different from the K1 (which samples AF on an ADC pin the K5
 * does not have): TX is true Bell 202 AFSK from the BK4819 tone
 * generator, REG_71 rewritten 1200/2200 Hz at each NRZI transition,
 * bits timed on the SysTick counter (the K1 modulator). The BK4819
 * hardware FSK engine only makes 1200/1800 Hz, which hardware TNCs
 * such as the TH-D75 may not decode, so it is not used for TX. RX uses
 * that FSK engine in FFSK 1200/1800 mode as a raw bit pipe: its sync
 * detector is pointed at the NRZI encoding of a run of AX.25 flags
 * (0xFEFE), then raw line bits stream through the FIFO and software
 * NRZI-decodes, hunts flags, destuffs and checks the FCS (the receive
 * arrangement proven by the TA1JS APRS firmware on this hardware).
 * Interrupts are never masked; every TX wait is iteration-guarded, so
 * a stuck clock aborts the transmission instead of holding the carrier
 * (the K1 v0.2 lesson).
 *
 * Broadcast FM (F+0 / side-key FM action) in APRS mode: the
 * broadcast screen is foreground normally and the BK1080 keeps
 * playing while the BK4819 FSK engine listens underneath
 * (speaker amp on, REG_48 gains zero, so only the broadcast is
 * audible; APRS itself has no sound to switch to). No capture/
 * carrier switching. A new valid message only (never ACK/REJ or
 * a duplicate copy) brings the APRS screen foreground and runs
 * the F4HWN SetEOT sequence (400/400/500/600 Hz beeps and/or
 * green LED blink per the SetEOT setting; 0 = silent, no blink),
 * each tone briefly muting the broadcast; inbox shows, auto-ack
 * transmits, broadcast audio resumes in the background on the
 * APRS screen. F+0 there returns broadcast to the foreground; F+0 or
 * EXIT on the broadcast screen turns broadcast off to the APRS
 * screen; EXIT on the APRS screen stays in APRS. PTT on the
 * broadcast screen exits broadcast without sending; PTT on the
 * APRS screen sends as normal, muting broadcast for the burst.
 * Leaving APRS mode turns broadcast off.
 *
 * Profile storage: three EEPROM holes unused by this firmware and by
 * CHIRP's layout - 0x0E30 (16 B), 0x0F20 (16 B) and the channel-name
 * tail 0x1BD0 (48 B) - 80 bytes total, checksummed. No CHIRP-visible
 * field moves. A factory reset wipes the first two holes, so the
 * profile resets with it (checksum then fails, defaults load).
 *
 * Licensed under the Apache License, Version 2.0.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifndef APRSMSG_HOST_TEST
#include "../misc.h"
#include "../radio.h"
#include "../settings.h"
#include "../audio.h"
#include "../functions.h"
#include "../driver/bk4819.h"
#include "../driver/bk4819-regs.h"
#include "../driver/eeprom.h"
#include "../driver/keyboard.h"
#include "../driver/st7565.h"
#include "../driver/system.h"
#include "../driver/systick.h"
#include "../driver/backlight.h"
#include "ARMCM0.h"
#include "../ui/helper.h"
#include "../ui/main.h"
#include "../ui/ui.h"
#ifdef ENABLE_FMRADIO
#include "../driver/bk1080.h"
#include "fm.h"
#endif
#include "app.h"
#include "aprsmsg.h"
#ifdef ENABLE_FLASHLIGHT
#include "flashlight.h"
#endif
#endif

/* ================= core (host-testable) ================= */

#define AM_CALL_MAX   6u
#define AM_MSG_MAX    54u   /* K1 allows 67; EEPROM holes cap this at 54 */
#define AM_PATH_MAX   3u    /* 0 DIRECT, 1 WIDE1-1, 2 WIDE1-1,WIDE2-1, 3 ARISS */
#define AM_FRAME_MAX  (7u + 7u + 14u + 2u + 1u + 9u + 1u + AM_MSG_MAX + 3u + 2u)
#define AM_RX_MAX     192u

#define AM_MAX_TX        4u      /* hard cap: 1 send + 3 retries */
#define AM_RETRY_MS      30000u
#define AM_GIVEUP_MS     135000u
#define AM_ACK_DELAY_MS  900u
#define AM_ACK_DEFER_MS  5000u
#define AM_RETRY_DEFER_MS 5000u
#define AM_SEND_DEFER_MS 2000u
#define AM_KEY_BLANK_MS  500u
#define AM_ACK_DEDUP_MS  60000u
#define AM_ACK_RATE_MS   10000u

/* Fresh key press edge for the modal loops. The loop must seed
 * `held` with the key still physically down on entry (the * that
 * opened the inbox, MENU/# that opened compose): the press event
 * fires on debounce while the finger is still down, and the modal
 * starts ~10 ms later, so an unseeded held=INVALID reads that same
 * press as new -- in the inbox * is also exit, so it closed
 * instantly and looked like * did nothing (767d59b). */
static bool am_key_press_edge(unsigned held, unsigned key, unsigned invalid)
{
    return key != held && key != invalid;
}

/* Modal-loop side-key flashlight trigger. The inbox/editor loops
 * poll keys directly and block the main loop, so ACTION_Handle
 * never sees side keys there. Only the flashlight action is
 * honoured inside a modal (other side actions could tear down
 * the modal state); short press fires on release, long press at
 * 400 ms held, matching ACTION_Handle's short/long split.
 * flashAct is ACTION_OPT_FLASHLIGHT, passed in to keep the core
 * free of settings.h. */
#define AM_SIDE_LONG_MS 400u
static bool am_side_flash_trigger(uint8_t shortAct, uint8_t longAct,
                                  uint8_t flashAct, uint32_t heldMs,
                                  bool released, bool longFired)
{
    if (longFired)
        return false;
    if (heldMs >= AM_SIDE_LONG_MS)
        return longAct == flashAct;
    return released && shortAct == flashAct;
}

typedef struct {
    char     own[AM_CALL_MAX];
    char     dst[AM_CALL_MAX];
    char     msg[AM_MSG_MAX];
    uint8_t  ownLen, dstLen, msgLen;
    uint8_t  ownSsid, dstSsid, path, level, num;
    int8_t   twist;
} am_profile_t;

static void am_defaults(am_profile_t *p)
{
    memset(p, 0, sizeof(*p));
    p->ownSsid = 7;
    p->level   = 66;
    p->num     = 1;
    memcpy(p->msg, "HELLO", 5);
    p->msgLen  = 5;
}

static bool am_call_char(char c)
{
    return (uint8_t)(c - 'A') <= 25u || (uint8_t)(c - '0') <= 9u;
}

static bool am_profile_valid(const am_profile_t *p)
{
    if (p->ownLen > AM_CALL_MAX || p->dstLen > AM_CALL_MAX ||
        p->msgLen > AM_MSG_MAX || p->path > AM_PATH_MAX ||
        p->ownSsid > 15u || p->dstSsid > 15u ||
        p->level < 10u || p->level > 127u ||
        p->twist < -4 || p->twist > 8 ||
        p->num < 1u || p->num > 99u)
        return false;
    for (uint8_t i = 0; i < p->ownLen; i++)
        if (!am_call_char(p->own[i])) return false;
    for (uint8_t i = 0; i < p->dstLen; i++)
        if (!am_call_char(p->dst[i])) return false;
    return true;
}

/* Broadcast (Fei 2026-12-17): ApDst not set = send to the APRS
 * broadcast addressee ALL, single TX, no ack wait/retry. Own
 * must still be set: invalid/empty own never transmits. */
static bool am_dst_broadcast(const am_profile_t *p)
{
    return p->dstLen == 0;
}
static bool am_profile_sendable(const am_profile_t *p)
{
    return am_profile_valid(p) && p->ownLen && p->msgLen;
}

/* Retry state machine, pure so host tests can drive it: while waiting
 * for an ack, retransmit at retryAt (deferred up to AM_RETRY_DEFER_MS
 * while the channel is busy), give up at the hard TX cap or giveUpAt. */
enum { AM_RETRY_NONE = 0, AM_RETRY_TX, AM_RETRY_GIVEUP };
static uint8_t am_retry_decision(uint32_t now, uint32_t retryAt,
                                 uint32_t giveUpAt, uint8_t txCount, bool busy)
{
    int32_t d = (int32_t)(now - retryAt);
    if (d < 0 || (busy && d < (int32_t)AM_RETRY_DEFER_MS))
        return AM_RETRY_NONE;
    if (txCount >= AM_MAX_TX || (int32_t)(now - giveUpAt) >= 0)
        return AM_RETRY_GIVEUP;
    return AM_RETRY_TX;
}

/* Parse "CALL", "CALL-7", "CALL-0" into call+ssid. Empty clears.
 * Returns false (outputs untouched) on any invalid form. */
static bool am_parse_station(const char *s, uint8_t len,
                             char *call, uint8_t *callLen, uint8_t *ssid)
{
    if (len == 0) { *callLen = 0; *ssid = 0; return true; }
    uint8_t dash = 0xFF;
    for (uint8_t i = 0; i < len; i++) {
        if (s[i] == '-') {
            if (dash != 0xFF) return false;
            dash = i;
        }
    }
    uint8_t clen = (dash == 0xFF) ? len : dash;
    if (clen == 0 || clen > AM_CALL_MAX) return false;
    for (uint8_t i = 0; i < clen; i++)
        if (!am_call_char(s[i])) return false;
    uint8_t ss = 0;
    if (dash != 0xFF) {
        if (dash + 1u >= len) return false;
        for (uint8_t i = dash + 1u; i < len; i++) {
            if (s[i] < '0' || s[i] > '9') return false;
            ss = (uint8_t)(ss * 10u + (s[i] - '0'));
            if (ss > 15u) return false;
        }
    }
    memcpy(call, s, clen);
    *callLen = clen;
    *ssid = ss;
    return true;
}

static char *am_put(char *o, const char *s) { while (*s) *o++ = *s++; return o; }

static uint8_t am_clamp_num(uint8_t v)
{
    return (v < 1u || v > 99u) ? 1u : v;
}

/* APRS-mode persistence, stored in the profile pad byte (checksummed,
 * no CHIRP-visible field): 0xA0|prevMode (FM/AM/USB) = reboot into
 * APRS, anything else = do not. Invalid values never stick. */
static uint8_t am_persist_encode(uint8_t prev)  /* prev: FM/AM/USB */
{
    return (uint8_t)(0xA0u | prev);
}
static bool am_persist_decode(uint8_t v, uint8_t *prev)
{
    if (v < 0xA0u || v > 0xA2u) return false;
    *prev = 0;   /* FM; AM/USB prev modes removed */
    return true;
}

/* Boot into APRS when it was persisted, or by default on a
 * fresh/factory radio (no valid APRS profile in EEPROM yet --
 * factory reset wipes the profile holes). A valid profile with
 * persist cleared means the user chose FM: stay in FM. */
static bool am_boot_into_aprs(uint8_t persist, bool profileValid)
{
    uint8_t prev;
    return !profileValid || am_persist_decode(persist, &prev);
}

static char *am_put2(char *o, uint8_t v)
{
    if (v > 99u) v = 99u;   /* never render a 3-digit/garbage number */
    uint8_t tens = 0;
    while (v >= 10u) { v = (uint8_t)(v - 10u); tens++; }
    *o++ = (char)('0' + tens);
    *o++ = (char)('0' + v);
    return o;
}

/* "VA3XYZ-7", or "VA3XYZ" when the SSID is 0 */
static char *am_put_call(char *o, const char *call, uint8_t len, uint8_t ssid)
{
    memcpy(o, call, len); o += len;
    if (ssid) {
        *o++ = '-';
        if (ssid >= 10u) { *o++ = '1'; ssid = (uint8_t)(ssid - 10u); }
        *o++ = (char)('0' + ssid);
    }
    return o;
}

static bool am_eq_call(const char *a, uint8_t alen, const char *b, uint8_t blen)
{
    if (alen != blen) return false;
    while (alen--) if (*a++ != *b++) return false;
    return true;
}

/* Status line while waiting (diag screen; the main screen uses
 * the compact path+status form below): "wait ack07 try1/4". */
#if defined(APRSMSG_DIAG) || defined(APRSMSG_HOST_TEST)
static char *am_format_wait(char *o, uint8_t ackNum, uint8_t txCount)
{
    o = am_put(o, "wait ack");
    o = am_put2(o, am_clamp_num(ackNum));
    o = am_put(o, " try");
    *o++ = (char)('0' + (txCount > AM_MAX_TX ? AM_MAX_TX : txCount));
    o = am_put(o, "/4");
    *o = 0;
    return o;
}
#endif

/* Main-screen APRS lines (pages 3-6). The small font is 6 px wide
 * at 7 px spacing, so 18 chars fill a 128 px page exactly; a 19th
 * char writes into the next page's framebuffer (the old
 * "VA3EMQ-5>VA3EMQ DIRECT" line spilled "DIRECT" remnants into the
 * message line below). Every builder here returns at most
 * AM_LINE_MAX chars, with '~' marking a cut, and am_line clamps
 * again as a safety net. */
#define AM_LINE_MAX 18u
static const char *const am_path_names[4] = {
    "DIRECT", "WIDE1-1", "WIDE1+2", "ARISS"
};
enum { AM_ACK_NONE = 0, AM_ACK_OK, AM_ACK_REJ, AM_ACK_GAVEUP, AM_ACK_WAIT,
       AM_ACK_BCAST };

static char *am_fit_line(char *buf)
{
    if (strlen(buf) > AM_LINE_MAX) {
        buf[AM_LINE_MAX - 1u] = '~';
        buf[AM_LINE_MAX] = 0;
    }
    return buf;
}

/* Page 3: "VA3EMQ-5>VA3EMQ" (path moved to the status line). The
 * worst case, two 6-char calls with 2-digit SSIDs, is 19 chars
 * and is cut to 17 + '~'. */
static char *am_format_own_dst(char *buf, const am_profile_t *p)
{
    char *o = buf;
    o = p->ownLen ? am_put_call(o, p->own, p->ownLen, p->ownSsid)
                  : am_put(o, "set ApOwn");
    *o++ = '>';
    o = p->dstLen ? am_put_call(o, p->dst, p->dstLen, p->dstSsid)
                  : am_put(o, "ALL");   /* no ApDst = broadcast */
    *o = 0;
    return am_fit_line(buf);
}

/* Pages 4-5: inbox "VA3EFZ-7:HELLO" or outgoing message over
 * two 18-char lines (Fei 2026-12-16: signal line removed, message
 * gets both lines). '~' at end of line 2 marks a cut past 36. */
static void am_format_msg_lines(char *l1, char *l2, const char *from,
                                uint8_t fromLen, uint8_t fromSsid,
                                const char *inbox, uint8_t inboxLen,
                                const char *msg, uint8_t msgLen)
{
    char full[40];
    char *o = full;
    if (fromLen) {
        o = am_put_call(o, from, fromLen, fromSsid);
        *o++ = ':';
        msg = inbox;
        msgLen = inboxLen;
    }
    uint8_t room = (uint8_t)(37u - (o - full));
    if (msgLen > room)
        msgLen = room;
    memcpy(o, msg, msgLen);
    o[msgLen] = 0;
    memcpy(l1, full, 18);
    l1[18] = 0;
    if (strlen(full) <= 18u) {
        l1[strlen(full)] = 0;
        l2[0] = 0;
    } else {
        strcpy(l2, full + 18);
        am_fit_line(l2);
    }
}

/* Page 6: path + status, e.g. "DIRECT PTT", "DIRECT wait07 1/4"
 * (longest "WIDE1-1 wait99 4/4" = 18), "DIRECT ACK 07". A note
 * (error) replaces the whole line in the caller. */
static char *am_format_path_status(char *buf, uint8_t path,
                                   uint8_t ackState, uint8_t ackNum,
                                   uint8_t txCount)
{
    char *o = am_put(buf, am_path_names[path & 3u]);
    *o++ = ' ';
    if (ackState == AM_ACK_WAIT) {
        o = am_put(o, "wait");
        o = am_put2(o, am_clamp_num(ackNum));
        *o++ = ' ';
        *o++ = (char)('0' + (txCount > AM_MAX_TX ? AM_MAX_TX : txCount));
        o = am_put(o, "/4");
    } else if (ackState == AM_ACK_OK || ackState == AM_ACK_REJ ||
               ackState == AM_ACK_GAVEUP) {
        o = am_put(o, ackState == AM_ACK_OK ? "ACK " :
                      ackState == AM_ACK_REJ ? "REJ " : "no ack ");
        o = am_put2(o, ackNum);
    } else if (ackState == AM_ACK_BCAST) {
        o = am_put(o, "bcast sent");
    } else {
        o = am_put(o, "PTT");
    }
    *o = 0;
    return buf;
}

/* CRC-16/X.25 (AX.25 FCS), one byte */
static uint16_t am_crc_byte(uint16_t c, uint8_t v)
{
    c ^= v;
    for (uint8_t i = 0; i < 8u; i++)
        c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
    return c;
}

static uint8_t am_encode_addr(uint8_t *f, const char *call, uint8_t len,
                              uint8_t ssid, bool last)
{
    for (uint8_t i = 0; i < 6u; i++)
        f[i] = (uint8_t)((i < len ? call[i] : ' ') << 1);
    f[6] = (uint8_t)(0x60u | (ssid << 1) | (last ? 1u : 0u));
    return 7;
}

/* Build the AX.25 UI frame. num != 0 appends {NN (a message); num == 0
 * is an auto-ack whose text is "ackNN". Returns frame length incl FCS. */
static uint8_t am_build_frame(const am_profile_t *p, const char *dst,
                              uint8_t dstLen, uint8_t dstSsid,
                              const char *text, uint8_t textLen, uint8_t num,
                              uint8_t *f)
{
    uint8_t k = 0;
    k += am_encode_addr(f + k, "APZK5", 5, 0, false);
    const bool hasPath = p->path != 0;
    k += am_encode_addr(f + k, p->own, p->ownLen, p->ownSsid, !hasPath);
    if (p->path == 1 || p->path == 2) {
        k += am_encode_addr(f + k, "WIDE1", 5, 1, p->path == 1);
        if (p->path == 2)
            k += am_encode_addr(f + k, "WIDE2", 5, 1, true);
    } else if (p->path == 3) {
        k += am_encode_addr(f + k, "ARISS", 5, 0, true);
    }
    f[k++] = 0x03;   /* UI */
    f[k++] = 0xF0;   /* no layer 3 */
    f[k++] = ':';
    char *o = am_put_call((char *)f + k, dst, dstLen, dstSsid);
    memset(o, ' ', (size_t)((char *)f + k + 9u - o));
    o = (char *)f + k + 9u;
    *o++ = ':';
    memcpy(o, text, textLen); o += textLen;
    if (num) { *o++ = '{'; o = am_put2(o, num); }
    k = (uint8_t)(o - (char *)f);
    uint16_t c = 0xFFFFu;
    for (uint8_t i = 0; i < k; i++) c = am_crc_byte(c, f[i]);
    c ^= 0xFFFFu;
    f[k++] = (uint8_t)c;
    f[k++] = (uint8_t)(c >> 8);
    return k;
}

/* HDLC receiver over raw line levels (after NRZI): flags, destuffing,
 * FCS. Feed one line level per bit; returns frame length (FCS stripped)
 * when a good UI frame completes, else 0. */
typedef struct {
    uint8_t  buf[AM_RX_MAX];
    uint16_t n;
    uint16_t crc;
    uint8_t  sr, ones, byte, nb, last;
    bool     inframe, haveLast;
} am_hdlc_t;

static uint8_t am_is_ui(const uint8_t *f, uint16_t n)
{
    if (n < 18u) return 0;
    uint16_t end = (uint16_t)(n - 2u), e = 13;
    while (!(f[e] & 1u) && e + 7u < end) e += 7;
    if ((f[e] & 1u) && e + 2u < end && f[e + 1] == 0x03u && f[e + 2] == 0xF0u)
        return (uint8_t)(e + 3u);
    return 0;
}

#ifdef APRSMSG_DIAG
static uint16_t am_diag_irq, am_diag_words, am_diag_polls, am_diag_carrier,
                am_diag_reg0b, am_diag_afmax;
static uint8_t am_diag_sync, am_diag_full, am_diag_fin, am_diag_frames,
               am_diag_fcsfail, am_diag_variant, am_diag_phase;
#endif

static uint16_t am_hdlc_bit(am_hdlc_t *m, uint8_t level)
{
    if (!m->haveLast) { m->haveLast = true; m->last = level; return 0; }
    uint8_t b = (level == m->last) ? 1u : 0u;   /* NRZI decode */
    m->last = level;
    m->sr = (uint8_t)((m->sr >> 1) | (b << 7));
    if (m->sr == 0x7Eu) {
        uint16_t done = 0;
        if (m->inframe && m->n >= 18u && m->crc == 0xF0B8u && am_is_ui(m->buf, m->n))
            done = (uint16_t)(m->n - 2u);
#ifdef APRSMSG_DIAG
        else if (m->inframe && m->n >= 18u)
            am_diag_fcsfail++;
#endif
        m->inframe = true;
        m->n = 0; m->crc = 0xFFFFu;
        m->ones = m->byte = m->nb = 0;
        return done;
    }
    if (b) {
        if (++m->ones > 6u) { m->ones = 7; m->inframe = false; return 0; }
    } else {
        if (m->ones == 5u) { m->ones = 0; return 0; }
        m->ones = 0;
    }
    if (!m->inframe) return 0;
    m->byte |= (uint8_t)(b << m->nb);
    if (++m->nb == 8u) {
        if (m->n < AM_RX_MAX) {
            m->crc = am_crc_byte(m->crc, m->byte);
            m->buf[m->n++] = m->byte;
        } else m->inframe = false;
        m->byte = m->nb = 0;
    }
    return 0;
}

/* Parse result for one received UI frame (FCS already stripped). */
enum { AM_RX_IGNORE = 0, AM_RX_ACK, AM_RX_REJ, AM_RX_MSG };
typedef struct {
    uint8_t kind;
    char    src[AM_CALL_MAX];
    uint8_t srcLen, srcSsid;
    char    text[AM_MSG_MAX];
    uint8_t textLen;
    uint8_t num;        /* ack/rej number, or message {NN (0 = unnumbered) */
    bool    bcast;      /* addressed to ALL: inbox, never auto-ack/rej */
} am_rx_t;

/* Multi-message inbox ring (RAM only), newest first by index.
 * Unread rule like K1/D75: only the message actually displayed
 * counts read (full-screen inbox shows one at a time); if
 * the ring is full and the oldest slot is still unread, a new
 * numbered message is rejected (rejNN, not stored, no alert)
 * and an unnumbered one silently ignored. Otherwise the oldest
 * (read) slot is overwritten. Duplicate = same sender SSID +
 * number + one-byte text hash (collision can only ack instead
 * of store, never lose a stored message). */
#define AM_INBOX_N 16u   /* power of two: mask, no division */
enum { AM_IN_DUP = 0, AM_IN_STORED, AM_IN_REJ, AM_IN_IGNORE };
typedef struct {
    char    text[AM_MSG_MAX + 1u];   /* NUL-terminated for row draw */
    char    from[AM_CALL_MAX];
    uint8_t len, fromLen, ssid, num, hash, unread;
} am_inbox_msg_t;
typedef struct {
    am_inbox_msg_t m[AM_INBOX_N];
    uint8_t head, count;   /* head = next slot to write */
} am_inbox_t;
static uint8_t am_msg_hash(const am_rx_t *r)
{
    uint8_t h = (uint8_t)(r->srcSsid + r->num + r->textLen + r->srcLen);
    for (uint8_t i = 0; i < r->srcLen; i++) h = (uint8_t)(h + r->src[i]);
    for (uint8_t i = 0; i < r->textLen; i++) h = (uint8_t)(h + r->text[i]);
    return h;
}
static const am_inbox_msg_t *am_inbox_at(const am_inbox_t *b, uint8_t idx)
{
    return &b->m[(b->head - 1u - idx) & (AM_INBOX_N - 1u)];
}
static uint8_t am_inbox_push(am_inbox_t *b, const am_rx_t *r)
{
    uint8_t h = am_msg_hash(r);
    for (uint8_t i = 0; i < b->count; i++) {
        const am_inbox_msg_t *e = am_inbox_at(b, i);
        if (e->hash == h && e->num == r->num && e->ssid == r->srcSsid)
            return AM_IN_DUP;
    }
    if (b->count == AM_INBOX_N &&
        am_inbox_at(b, AM_INBOX_N - 1u)->unread)
        return r->num ? AM_IN_REJ : AM_IN_IGNORE;
    am_inbox_msg_t *e = &b->m[b->head];
    memcpy(e->text, r->text, r->textLen);
    e->text[r->textLen] = 0;
    memcpy(e->from, r->src, r->srcLen);
    e->len = r->textLen; e->fromLen = r->srcLen;
    e->ssid = r->srcSsid; e->num = r->num; e->hash = h; e->unread = 1;
    b->head = (uint8_t)((b->head + 1u) & (AM_INBOX_N - 1u));
    if (b->count < AM_INBOX_N) b->count++;
    return AM_IN_STORED;
}
/* Mark only the displayed message read: opening the inbox or an
 * arrival while it is open must not mark unseen messages read,
 * or the full+oldest-unread reject rule is defeated (Fei
 * 2026-12-17: 20 messages all ACKed, never rejected). */
static void am_inbox_mark_read_at(am_inbox_t *b, uint8_t idx)
{
    if (idx < b->count)
        b->m[(b->head - 1u - idx) & (AM_INBOX_N - 1u)].unread = 0;
}
static bool am_inbox_any_unread(const am_inbox_t *b)
{
    for (uint8_t i = 0; i < b->count; i++)
        if (am_inbox_at(b, i)->unread) return true;
    return false;
}

/* Red LED arbitration (Fei 2026-12-17): solid = TX, slow flash
 * 200 ms on / 1.8 s off = unread inbox message, green RX (incl.
 * the SetEOT green blink) overrides the flash, otherwise off.
 * Pure so the priority/phase is host-tested; am_step drives the
 * GPIO from it every 10 ms. */
#define AM_LED_FLASH_PERIOD_MS 2000u
#define AM_LED_FLASH_ON_MS      200u
static bool am_led_red(bool tx, bool green, bool unread, uint32_t now)
{
    if (tx) return true;
    if (green || !unread) return false;
    return (now % AM_LED_FLASH_PERIOD_MS) < AM_LED_FLASH_ON_MS;
}

/* Green LED arbitration (Fei 2026-12-17: green on with nothing
 * received). Green means carrier-qualified FSK capture (debounced
 * hold in am_step) or the SetEOT blink on-phase, nothing else.
 * am_step is the only green writer in APRS mode and re-drives it
 * on change plus every ~1 s, so no other path (EOT step, TX
 * teardown, squelch IRQ) can latch it on. Pure/host-tested.
 * EOT phase: UI_MAIN_EotStep500ms writes counter&1 for counter
 * 0..8 then increments, so the on-phase is counter 2,4,6,8 after
 * a step; counter 0 (not started) and 9 (done) are off. */
static bool am_eot_green_phase(uint8_t setEot, int8_t blinkLed,
                               int8_t counter)
{
    return setEot > 1u && blinkLed == 2 && counter >= 2 &&
           counter <= 8 && !(counter & 1);
}
static bool am_led_green(bool rxHold, bool eotPhase)
{
    return rxHold || eotPhase;
}

static bool am_addressee_is_us(const am_profile_t *p, const uint8_t *a)
{
    uint8_t n = 0;
    while (n < 9u && a[n] > '-') n++;
    if (!am_eq_call((const char *)a, n, p->own, p->ownLen)) return false;
    if (n >= 9u || a[n] == ' ') return true;    /* no SSID given */
    uint8_t ssid = 0;
    for (uint8_t i = (uint8_t)(n + 1u); i < 9u && a[i] != ' '; i++) {
        if (a[i] < '0' || a[i] > '9') return false;
        ssid = (uint8_t)(ssid * 10u + (a[i] - '0'));
    }
    return ssid == p->ownSsid;
}

/* Broadcast addressee "ALL" (space-padded, optional -0). BLN
 * bulletins deliberately not taken: on a busy channel they
 * would flood the 16-slot inbox. */
static bool am_addressee_is_all(const uint8_t *a)
{
    if (a[0] != 'A' || a[1] != 'L' || a[2] != 'L') return false;
    if (a[3] == '-') {
        if (a[4] != '0') return false;
        for (uint8_t i = 5; i < 9u; i++)
            if (a[i] != ' ') return false;
        return true;
    }
    for (uint8_t i = 3; i < 9u; i++)
        if (a[i] != ' ') return false;
    return true;
}

static void am_parse_frame(const am_profile_t *p, const uint8_t *f,
                           uint16_t n, am_rx_t *r)
{
    memset(r, 0, sizeof(*r));
    r->kind = AM_RX_IGNORE;
    uint8_t infoOff = am_is_ui(f, (uint16_t)(n + 2u));
    if (!infoOff || !p->ownLen) return;
    for (uint8_t i = 0; i < 6u; i++) {
        char c = (char)(f[7 + i] >> 1);
        if (c != ' ') r->src[r->srcLen++] = c;
    }
    r->srcSsid = (uint8_t)((f[13] >> 1) & 15u);
    const uint8_t *info = f + infoOff;
    uint16_t ilen = (uint16_t)(n - infoOff);
    if (ilen < 11u || info[0] != ':' || info[10] != ':') return;
    r->bcast = am_addressee_is_all(info + 1);
    if (!r->bcast && !am_addressee_is_us(p, info + 1)) return;
    const uint8_t *text = info + 11;
    uint8_t tlen = (uint8_t)(ilen - 11u > AM_MSG_MAX + 3u ? AM_MSG_MAX + 3u
                                                          : ilen - 11u);
    while (tlen && text[tlen - 1u] <= ' ') tlen--;   /* Kenwood CR trim */
    if (!r->bcast && tlen == 5u && text[3] >= '0' && text[3] <= '9' &&
        text[4] >= '0' && text[4] <= '9' &&
        ((text[0] == 'a' && text[1] == 'c' && text[2] == 'k') ||
         (text[0] == 'r' && text[1] == 'e' && text[2] == 'j'))) {
        r->kind = (text[0] == 'a') ? AM_RX_ACK : AM_RX_REJ;
        r->num = (uint8_t)((text[3] - '0') * 10 + (text[4] - '0'));
        return;
    }
    if (am_eq_call(r->src, r->srcLen, p->own, p->ownLen) &&
        r->srcSsid == p->ownSsid)
        return;                                     /* own echo */
    uint8_t disp = tlen;
    if (tlen >= 3u && text[tlen - 3u] == '{' &&
        text[tlen - 2u] >= '0' && text[tlen - 2u] <= '9' &&
        text[tlen - 1u] >= '0' && text[tlen - 1u] <= '9') {
        r->num = (uint8_t)((text[tlen - 2u] - '0') * 10 + (text[tlen - 1u] - '0'));
        disp = (uint8_t)(tlen - 3u);
    }
    if (disp > AM_MSG_MAX) disp = AM_MSG_MAX;
    memcpy(r->text, text, disp);
    r->textLen = disp;
    r->kind = AM_RX_MSG;
}

/* Multi-tap keymap: key 0 = space, 1 = dash set, 2-9 letters.
 * Mode 0 upper, 1 lower, 2 digits (digit itself). */
static const char am_keymap[10][5] = {
    " 0", "-.,?", "ABC2", "DEF3", "GHI4",
    "JKL5", "MNO6", "PQRS", "TUV8", "WXYZ"
};
static uint8_t am_keymap_len(uint8_t key)
{
    return (key == 7 || key == 9) ? 4u : (key == 0 ? 2u : 4u);
}
static char am_multitap(uint8_t key, uint8_t pos, uint8_t mode)
{
    if (mode == 2) return (char)('0' + key);
    char c = am_keymap[key][pos % am_keymap_len(key)];
    if (mode == 1 && c >= 'A' && c <= 'Z') c = (char)(c + 32);
    return c;
}

/* Multi-tap state machine (pure, host-tested): quick repeat of the
 * same key cycles its letters, 800 ms after release the character
 * settles, holding a press 400 ms turns it into the digit.
 * Every press -- first or cycle -- restarts the hold timer: the
 * cycle branch originally left keyDownAt at the first press, so
 * the second tap was already >400 ms old and instantly converted
 * B to '2' (Fei 2026-12-17, # reply editor). */
#define AM_TAP_LONG_MS   400u
#define AM_TAP_SETTLE_MS 800u
typedef struct {
    bool     pend, longFired;
    uint8_t  key, pos;
    uint32_t pendAt, keyDownAt;
} am_tap_t;
enum { AM_TAP_NONE, AM_TAP_INSERT, AM_TAP_CYCLE,
       AM_TAP_LONG, AM_TAP_SETTLED };

static bool am_tap_is_cycle(const am_tap_t *t, uint8_t key, uint8_t mode)
{
    return t->pend && t->key == key && mode != 2;
}
/* Press: returns INSERT/CYCLE and the character in *out. Caller
 * checks am_tap_is_cycle + room first: a full editor must not
 * mutate the tap state for a press it cannot insert. */
static uint8_t am_tap_press(am_tap_t *t, uint8_t key, uint8_t mode,
                            uint32_t now, char *out)
{
    uint8_t act = AM_TAP_INSERT;
    if (am_tap_is_cycle(t, key, mode)) {
        t->pos = (uint8_t)((t->pos + 1u) % am_keymap_len(key));
        act = AM_TAP_CYCLE;
    } else {
        t->pend = mode != 2;
        t->key = key;
        t->pos = 0;
    }
    t->pendAt = now;
    t->keyDownAt = now;      /* hold timer per press, not per char */
    t->longFired = false;
    *out = am_multitap(key, t->pos, mode);
    return act;
}
static void am_tap_release(am_tap_t *t, uint32_t now)
{
    if (t->pend && !t->longFired)
        t->pendAt = now;    /* settle timer runs from release */
}
/* Tick from the editor loop: LONG = replace char with digit in
 * *out, SETTLED = pending char committed (redraw only). */
static uint8_t am_tap_tick(am_tap_t *t, bool held, uint32_t now,
                           char *out)
{
    if (!t->pend) return AM_TAP_NONE;
    if (held && !t->longFired &&
        (int32_t)(now - t->keyDownAt) >= (int32_t)AM_TAP_LONG_MS) {
        t->pend = false;
        t->longFired = true;
        *out = (char)('0' + t->key);
        return AM_TAP_LONG;
    }
    if (!held &&
        (int32_t)(now - t->pendAt) >= (int32_t)AM_TAP_SETTLE_MS) {
        t->pend = false;
        return AM_TAP_SETTLED;
    }
    return AM_TAP_NONE;
}

#ifndef APRSMSG_HOST_TEST
/* ================= platform ================= */

/* EEPROM holes (see header): 16 + 16 + 48 = 80 bytes, logical layout
 * [0..1] magic "AM" [2] ver [3] ownLen [4..9] own [10] ownSsid
 * [11] dstLen [12..17] dst [18] dstSsid [19] path [20] level
 * [21] twist+4 [22] num [23] msgLen [24..77] msg [78] persist
 * (APRS-mode reboot flag, see am_persist_encode) [79] cksum */
#define AM_EE_A 0x0E30u
#define AM_EE_B 0x0F20u
#define AM_EE_C 0x1BD0u
#define AM_EE_LEN 80u

static void am_ee_read(uint8_t *buf)
{
    EEPROM_ReadBuffer(AM_EE_A, buf, 16);
    EEPROM_ReadBuffer(AM_EE_B, buf + 16, 16);
    EEPROM_ReadBuffer(AM_EE_C, buf + 32, 48);
}
static void am_ee_write(const uint8_t *buf)
{
    for (uint8_t i = 0; i < 16; i += 8)
        EEPROM_WriteBuffer((uint16_t)(AM_EE_A + i), buf + i);
    for (uint8_t i = 0; i < 16; i += 8)
        EEPROM_WriteBuffer((uint16_t)(AM_EE_B + i), buf + 16 + i);
    for (uint8_t i = 0; i < 48; i += 8)
        EEPROM_WriteBuffer((uint16_t)(AM_EE_C + i), buf + 32 + i);
}

static uint8_t am_persist;   /* profile pad byte, 0 = not persisted */
static bool am_profile_loaded;  /* valid profile found in EEPROM */

static void am_load(am_profile_t *p)
{
    uint8_t b[AM_EE_LEN];
    am_ee_read(b);
    uint8_t ck = 0;
    for (uint8_t i = 0; i < AM_EE_LEN - 1u; i++) ck = (uint8_t)(ck + b[i]);
    am_defaults(p);
    am_persist = 0;
    am_profile_loaded = false;
    if (b[0] != 'A' || b[1] != 'M' || b[2] != 1 || ck != b[AM_EE_LEN - 1u])
        return;
    am_persist = b[78];
    p->ownLen = b[3];  memcpy(p->own, b + 4, 6);   p->ownSsid = b[10];
    p->dstLen = b[11]; memcpy(p->dst, b + 12, 6);  p->dstSsid = b[18];
    p->path = b[19];   p->level = b[20];
    p->twist = (int8_t)(b[21] - 4);
    p->num = am_clamp_num(b[22]);    p->msgLen = b[23];
    if (p->msgLen <= AM_MSG_MAX) memcpy(p->msg, b + 24, p->msgLen);
    if (!am_profile_valid(p)) { am_defaults(p); am_persist = 0; }
    else am_profile_loaded = true;
}

static void am_save(const am_profile_t *p)
{
    uint8_t b[AM_EE_LEN];
    memset(b, 0, sizeof(b));
    b[0] = 'A'; b[1] = 'M'; b[2] = 1;
    b[3] = p->ownLen;  memcpy(b + 4, p->own, 6);   b[10] = p->ownSsid;
    b[11] = p->dstLen; memcpy(b + 12, p->dst, 6);  b[18] = p->dstSsid;
    b[19] = p->path;   b[20] = p->level;
    b[21] = (uint8_t)(p->twist + 4);
    b[22] = p->num;    b[23] = p->msgLen;
    memcpy(b + 24, p->msg, p->msgLen);
    b[78] = am_persist;
    uint8_t ck = 0;
    for (uint8_t i = 0; i < AM_EE_LEN - 1u; i++) ck = (uint8_t)(ck + b[i]);
    b[AM_EE_LEN - 1u] = ck;
    am_ee_write(b);
    am_profile_loaded = true;
}

/* ms clock from the SysTick ISR counter (10 ms ticks, scheduler.c).
 * Counting VAL wraps here is broken: the modal loop samples about
 * every 11 ms (10 ms delay + work), slower than the 10 ms VAL period,
 * so wraps are missed and time runs roughly 10x slow - the 30 s ack
 * retry effectively never fired. The ISR counter cannot miss. */
extern volatile uint32_t gGlobalSysTickCounter;
static uint32_t am_now_ms(void)
{
    return gGlobalSysTickCounter * 10u;
}

/* ---- TX: true Bell 202 from the tone generator ---- */
#define AM_F_MARK  12389u   /* 1200 Hz */
#define AM_F_SPACE 22714u   /* 2200 Hz */

typedef struct {
    const am_profile_t *p;
    uint32_t next;      /* monotonic-cycle deadline of next bit edge */
    uint32_t lastVal;   /* last SysTick VAL seen (wrap detection) */
    uint32_t wraps;     /* SysTick wraps since TX start */
    uint8_t  space, ones;
    bool     err;
} am_tx_t;

static void am_set_tone(am_tx_t *t)
{
    uint32_t v = t->p->level;
    if (t->space) {
        v = (v * (uint32_t)(8 + t->p->twist)) >> 3;
        if (v > 127u) v = 127u;
    }
    BK4819_WriteRegister(BK4819_REG_71, t->space ? AM_F_SPACE : AM_F_MARK);
    BK4819_WriteRegister(BK4819_REG_70,
        (uint16_t)(BK4819_REG_70_ENABLE_TONE1 | (v << 8)));
}

/* Monotonic cycle count built from the down-counting SysTick VAL
 * (480000 cycles = 10 ms at 48 MHz). Polled every bit (0.83 ms), so
 * wrap detection cannot miss. A raw VAL deadline is NOT usable: once
 * the deadline wraps past 0, next-VAL goes positive-large and a
 * "wait while negative" test exits immediately, firing a burst of
 * zero-duration bits and destroying the frame (the K1 modulator uses
 * a monotonic clock for exactly this reason). */
static uint32_t am_tx_cycles(am_tx_t *t)
{
    uint32_t v = SysTick->VAL;
    if (v > t->lastVal) t->wraps++;
    t->lastVal = v;
    return t->wraps * 480000u + (480000u - v);
}

/* Wait until the next bit edge; one bit is 40000 cycles at 48 MHz.
 * Iteration-guarded: a frozen clock aborts instead of holding TX. */
static void am_wait_bit(am_tx_t *t)
{
    uint32_t guard = 0;
    while ((int32_t)(am_tx_cycles(t) - t->next) < 0) {
        if (++guard > 400000u) { t->err = true; return; }
    }
    t->next += 40000u;
}

static void am_send_bit(am_tx_t *t, uint8_t b)
{
    am_wait_bit(t);
    if (t->err) return;
    if (!b) { t->space ^= 1u; am_set_tone(t); }
}

static void am_send_byte(am_tx_t *t, uint8_t v, bool stuff)
{
    for (uint8_t i = 0; i < 8u && !t->err; i++) {
        uint8_t b = (uint8_t)(v & 1u);
        v >>= 1;
        am_send_bit(t, b);
        if (stuff) {
            if (!b) t->ones = 0;
            else if (++t->ones == 5u) { am_send_bit(t, 0); t->ones = 0; }
        }
    }
}

static void am_rx_stop(void);
static bool am_active;
/* LED state, declared here so TX teardown / RX stop / APRS exit
 * (which write the GPIOs off directly) can keep am_step's
 * arbitration bookkeeping in sync. */
static uint8_t am_greenHold, am_busySlots;
static bool am_greenOn;        /* last green state am_step drove */
static uint8_t am_greenResync; /* steps until forced re-drive */
static bool am_redOn;          /* last red state we drove */
static uint8_t am_redResync;   /* steps until forced re-drive */
static uint32_t am_captureSince; /* capture start, for the cap */

/* One frame on the air on the TX VFO, then back to RX. Caller checked
 * the profile is complete and TX is allowed. Returns false on abort.
 * Callers re-arm RX (am_rx_arm) after every call, success or not. */
static bool am_transmit(const am_profile_t *p, const uint8_t *frame, uint8_t n)
{
    am_rx_stop();   /* FSK engine (REG_58/59) must not share the modulator */
    gCurrentVfo->Modulation = MODULATION_FM;  /* PrepareTX rejects APRS */
    RADIO_PrepareTX();
    if (gCurrentFunction != FUNCTION_TRANSMIT) {
        if (am_active) gCurrentVfo->Modulation = MODULATION_APRS;
        return false;
    }
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
    AUDIO_AudioPathOff();
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister(BK4819_REG_51, 0);   /* no CTCSS/DCS under AFSK */
    BK4819_EnterTxMute();
    BK4819_EnableTXLink();
    SYSTEM_DelayMs(50);
    am_tx_t t = { p, 0, SysTick->VAL, 0, 0, 0, false };
    t.next = am_tx_cycles(&t) + 40000u;       /* first edge one bit out */
    am_set_tone(&t);                          /* mark */
    BK4819_ExitTxMute();
    for (uint16_t i = 0; i < (uint16_t)(40u + n + 3u) && !t.err; i++)
        am_send_byte(&t,
            (i < 40u || i >= (uint16_t)(40u + n)) ? 0x7Eu : frame[i - 40u],
            i >= 40u && i < (uint16_t)(40u + n));
    if (!t.err) am_wait_bit(&t);              /* last bit plays out */
    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    /* Clean unkey: no roger beep / CSS tail after an APRS frame.
     * EnableTXLink disabled the RX link and RX DSP (REG_30) and
     * RADIO_SetupRegisters does not restore them - stock firmware
     * gets RX back via the roger-beep path writing REG_30=0xC1FE.
     * Skipping that left the receiver dead after the first TX, so
     * no ack could ever be heard. Restore RX explicitly, and put
     * the AF path back to FM (TX set it to MUTE; the reference RX
     * arrangement keeps AF=FM and only silences the speaker amp). */
    BK4819_ExitTxMute();
    BK4819_RX_TurnOn();
    RADIO_SetupRegisters(false);
    FUNCTION_Select(FUNCTION_FOREGROUND);
    RADIO_SetModulation(MODULATION_FM);
    AUDIO_AudioPathOff();
    gEnableSpeaker = false;
    if (am_active) gCurrentVfo->Modulation = MODULATION_APRS;
#ifdef ENABLE_FMRADIO
    /* FUNCTION_Transmit muted the BK1080 for the TX burst; resume
     * the broadcast right after. Caller re-arms APRS RX (amp on,
     * gains zero), so both keep running. Screen stays as-is. */
    if (gFmRadioMode)
        FM_Start();
#endif
    return !t.err;
}

/* ---- RX: BK4819 FSK engine as raw bit pipe ---- */
#define AM_RX_IRQ_MASK ((1u << 13) | (1u << 12) | (1u << 1)) /* finished|almost-full|sync */

static void am_rx_arm(void)
{
    /* Replicate the stock receive state APP_StartListening sets up
     * (app/app.c): RX link/DSP on, AF path FM, speaker amp on.
     * Diag v3 proved the modal screen never had this: variant 3
     * turned the amp on but arm forced AF_MUTE, variant 4 set
     * AF_FM with the amp off, main had AF_FM with the amp off -
     * no build ever had AF FM + amp on together, and FSK sync
     * never fired. Silence comes from REG_48 gains at zero, not
     * from muting AF or the amp. Diag variant 3 raises the gains
     * so AFSK is audible as AF-alive proof; variant 4 disables
     * the DTMF decoder. Arm otherwise stays reference-exact: no
     * RX_TurnOn pulse, no EnterTxMute (REG_50), no REG_51 write -
     * diag v3 did all three, no reference RX path does, and each
     * is a demod-gate suspect. RX link restore after TX lives in
     * am_transmit teardown + entry, not here. No variant may key
     * TX: diag send/ack/retry are compiled out. */
    BK4819_SetAF(BK4819_AF_FM);
#ifdef APRSMSG_DIAG
    if (am_diag_variant == 4u)
        BK4819_DisableDTMF();
    else
#endif
        BK4819_EnableDTMF();
#ifdef APRSMSG_DIAG
    BK4819_WriteRegister(BK4819_REG_48, am_diag_variant == 3u ?
        (uint16_t)((11u << 12) | (58u << 4) | 8u) : (11u << 12));
#else
    BK4819_WriteRegister(BK4819_REG_48, 11u << 12);  /* gains zero */
#endif
    gEnableSpeaker = true;
    FUNCTION_Select(FUNCTION_RECEIVE);
    BK4819_WriteRegister(BK4819_REG_70, (1u << 15) | (1u << 7) | 96u);
    BK4819_WriteRegister(BK4819_REG_71, AM_F_SPACE);
    BK4819_WriteRegister(BK4819_REG_72, AM_F_MARK);
#ifdef APRSMSG_DIAG
    {
        uint8_t mode = am_diag_variant == 1u ? 4u :
                       am_diag_variant == 2u ? 0u : 7u;
        /* bit 13 set, as reference/main: diag v3 dropped it in
         * every variant, so the exact reference word was never
         * tested on air. */
        BK4819_WriteRegister(BK4819_REG_58,
            (uint16_t)((1u << 13) | (mode << 10) | (3u << 8) |
                       (3u << 6) | (mode == 7u ? 1u : mode) << 1 | 1u));
    }
#else
    BK4819_WriteRegister(BK4819_REG_58,
        (1u << 13) | (7u << 10) | (3u << 8) | (3u << 6) | (1u << 1) | 1u);
#endif
    BK4819_WriteRegister(BK4819_REG_5A, 0xFEFE);  /* NRZI flag-run sync */
#ifdef APRSMSG_DIAG
    BK4819_WriteRegister(BK4819_REG_5B,
                         am_diag_variant == 5u ? 0xFEFE : 0);
#endif
    BK4819_WriteRegister(BK4819_REG_5C, 0xAA30);  /* engine CRC off */
    BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)(239u << 8));
    BK4819_WriteRegister(BK4819_REG_5E, (64u << 3) | 4u);
    uint16_t mask = BK4819_ReadRegister(BK4819_REG_3F);
    BK4819_WriteRegister(BK4819_REG_3F, (uint16_t)(mask | AM_RX_IRQ_MASK));
    /* No REG_02 clear here: the proven reference arm does not write
     * it, and stock CheckRadioInterrupts clears before reading, so
     * a write may do more than clear the IRQ pin. */
#ifdef APRSMSG_DIAG
    if (am_diag_variant == 5u) {
        BK4819_WriteRegister(BK4819_REG_59, 0x4068);
        BK4819_WriteRegister(BK4819_REG_59, 0x1068);
    } else
#endif
    {
        BK4819_WriteRegister(BK4819_REG_59, 0x4000);  /* clear RX FIFO */
        BK4819_WriteRegister(BK4819_REG_59, 0x1000);  /* FSK RX enable */
    }
    /* Amp on LAST: final state identical to the proven arm
     * (AF FM + amp on + gains zero), but no register switching
     * reaches the speaker. FM idle keeps amp off entirely;
     * APRS arm previously turned amp on before REG_70/71/72/
     * 58/59 writes -- audible clip after each EOT tone. */
    AUDIO_AudioPathOn();
}

static void am_rx_stop(void)
{
    BK4819_WriteRegister(BK4819_REG_59, 0);
    BK4819_WriteRegister(BK4819_REG_58, 0);
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    am_greenOn = false;
    am_greenHold = am_busySlots = 0;
}

/* Drain FIFO words into HDLC. Returns frame length when a good UI
 * frame completes. Reading past the valid remainder feeds idle bits
 * after the closing flag, which the flag hunt discards. */
static uint16_t am_rx_drain(am_hdlc_t *h, uint8_t words)
{
    uint16_t done = 0;
#ifdef APRSMSG_DIAG
    am_diag_words = (uint16_t)(am_diag_words + words);
#endif
    while (words--) {
        uint16_t w = BK4819_ReadRegister(BK4819_REG_5F);
        for (uint8_t half = 0; half < 2u; half++) {
            uint8_t byte = (uint8_t)(half ? (w >> 8) : w);
            for (int8_t i = 7; i >= 0; i--) {   /* modem MSB first */
                uint16_t d = am_hdlc_bit(h, (uint8_t)((byte >> i) & 1u));
                if (d) done = d;
            }
        }
    }
    return done;
}

/* Poll the FSK FIFO; feed bits to HDLC. Returns frame length (FCS
 * stripped, frame in h->buf) when a good UI frame completes.
 * *busy is true while a capture is in progress (green LED, deferral).
 * *captureStart is the last FIFO activity time: a normal APRS frame
 * ends long before the 240-byte capture fills, so RX_FINISHED never
 * fires and the frame tail stays in the FIFO until the caller's
 * inactivity timeout drains it. */
static uint16_t am_irq_latch;
static bool am_background;
static uint16_t am_rx_poll(am_hdlc_t *h, bool *busy, bool *capturing,
                           uint32_t *captureStart)
{
    /* Stock IRQ protocol, exactly as CheckRadioInterrupts and
     * both reference APRS firmwares: gate on REG_0C IRQ request,
     * clear REG_02 first, then read it. Our previous raw REG_02
     * read never presented even the squelch-lost bit during a
     * strong D75 carrier (diag iXXXX stayed 0), so the bits are
     * apparently only presented through this sequence. Bounded
     * loop: stock is unbounded, a stuck IRQ must not hang UI. */
    uint16_t raw = am_irq_latch;
    am_irq_latch = 0;
    for (uint8_t i = 0; !am_background && i < 4u; i++) {
        if (!(BK4819_ReadRegister(BK4819_REG_0C) & 1u))
            break;
        BK4819_WriteRegister(BK4819_REG_02, 0);
        raw = (uint16_t)(raw | BK4819_ReadRegister(BK4819_REG_02));
    }
    uint16_t bits = raw & AM_RX_IRQ_MASK;
#ifdef APRSMSG_DIAG
    am_diag_polls++;
    if (BK4819_GetRSSI_dBm() > -100) am_diag_carrier++;
    am_diag_irq = (uint16_t)(am_diag_irq | raw);
    am_diag_reg0b = (uint16_t)(am_diag_reg0b |
                               BK4819_ReadRegister(BK4819_REG_0B));
    {   uint16_t af = BK4819_ReadRegister(BK4819_REG_6F) & 0x7Fu;
        if (af > am_diag_afmax) am_diag_afmax = af; }
    if (bits & (1u << 1)) am_diag_sync++;
    if (bits & (1u << 12)) am_diag_full++;
    if (bits & (1u << 13)) am_diag_fin++;
#endif
    if (!bits) { *busy = *capturing; return 0; }
    *captureStart = am_now_ms();
    if (bits & (1u << 1)) {           /* sync: flag run seen */
        *capturing = true;
        h->haveLast = false;
    }
    uint16_t done = 0;
    if (bits & ((1u << 12) | (1u << 13)))
        done = am_rx_drain(h, (bits & (1u << 13)) ? 8u : 4u);
    if (bits & (1u << 13)) {          /* capture finished: re-arm */
        *capturing = false;
        am_rx_arm();
    }
    *busy = *capturing;
    return done;
}

/* ================= modal UI ================= */

enum { AM_SCR_MAIN = 0, AM_SCR_INBOX, AM_SCR_EDIT };
enum { AM_ITEM_OWN = 0, AM_ITEM_DST, AM_ITEM_PATH, AM_ITEM_LEVEL,
       AM_ITEM_TWIST, AM_ITEM_NUM, AM_ITEM_MSG, AM_ITEM_SEND, AM_ITEM_COUNT };

typedef struct {
    am_profile_t p;
    am_hdlc_t    hdlc;
    uint8_t      screen, item, ackState, txCount, ackNum;
    uint8_t      sentLen;
    uint8_t      sentFrm[AM_FRAME_MAX];
    am_inbox_t   inbox;
    uint8_t      inboxSel;
    bool         inboxView;
    char         ackTo[AM_CALL_MAX];
    uint8_t      ackToLen, ackToSsid, ackPendNum, ackedNum;
    uint32_t     retryAt, giveUpAt, ackAt, sendReqAt, ackedAt, blankUntil;
    bool         running, dirty, capturing;
    uint32_t     captureStart;
    /* editor */
    char         edit[AM_MSG_MAX];
    uint8_t      editLen, editMax, cursor, mode;
    am_tap_t     tap;
    bool         editDone;
    am_profile_t backup;
    char         note[19];
} am_state_t;

#ifdef APRSMSG_DIAG
static const char *const am_item_names[AM_ITEM_COUNT] = {
    "Own", "Dest", "Path", "Level", "Twist", "Msg #", "Message", "SEND"
};
#endif

/* One small-font line, hard-clamped to 18 chars ('~' if cut): a
 * longer string would write past the page into the next line's
 * framebuffer (or past gFrameBuffer on page 6). */
static void am_line(uint8_t line, const char *s)
{
    char buf[AM_LINE_MAX + 1u];
    uint8_t n = 0;
    while (n < AM_LINE_MAX && s[n]) {
        buf[n] = s[n];
        n++;
    }
    if (s[n])
        buf[AM_LINE_MAX - 1u] = '~';
    buf[n] = 0;
    UI_PrintStringSmallNormal(buf, 0, 0, line);
}


/* Three 18-char rows of text starting at page `line`. */
static void am_text_rows(uint8_t line, const char *text, uint8_t len)
{
    for (uint8_t r = 0; r < 3u; r++) {
        char row[19];
        uint8_t at = (uint8_t)(r * 18u), n = 0;
        while (n < 18u && at + n < len) {
            row[n] = text[at + n];
            n++;
        }
        row[n] = 0;
        am_line((uint8_t)(line + r), row);
    }
}

static void am_draw(am_state_t *s)
{
    char buf[40];
    UI_DisplayClear();
    memset(gStatusLine, 0, sizeof(gStatusLine));
    if (s->screen == AM_SCR_EDIT) {
        char *o = am_put(buf,
#ifdef APRSMSG_DIAG
            am_item_names[s->item]
#else
            s->item == AM_ITEM_MSG ? "Message" :
            s->item == AM_ITEM_OWN ? "Own" : "Dest"
#endif
        );
        *o++ = ' ';
        *o++ = s->mode == 0 ? 'A' : s->mode == 1 ? 'a' : '1';
        *o = 0;
        am_line(0, buf);
        am_text_rows(1, s->edit, s->editLen);
        /* cursor underline */
        uint8_t cur = s->tap.pend ? s->tap.pos : s->cursor;
        if (cur > s->editLen) cur = s->editLen;
        uint8_t cx = (uint8_t)((cur % 18u) * 7u);
        uint8_t cy = (uint8_t)(1u + cur / 18u);
        if (cy < 7u)
            for (uint8_t i = 0; i < 6u; i++)
                gFrameBuffer[cy][cx + i] |= 0x80u;
        am_line(6, s->note[0] ? s->note : "MENU save EXIT no");
    } else if (s->screen == AM_SCR_INBOX) {
        /* Full-screen inbox: modal loop, digits cannot change
         * frequency. */
        if (s->inboxSel >= s->inbox.count && s->inbox.count)
            s->inboxSel = (uint8_t)(s->inbox.count - 1u);
        const am_inbox_msg_t *e = s->inbox.count ?
            am_inbox_at(&s->inbox, s->inboxSel) : NULL;
        char *o = am_put(buf, "INBOX ");
        o = am_put2(o, e ? (uint8_t)(s->inboxSel + 1u) : 0u);
        *o++ = '/';
        o = am_put2(o, s->inbox.count);
        *o = 0;
        am_line(0, buf);
        o = am_put(buf, e ? "From " : "Inbox empty");
        if (e) o = am_put_call(o, e->from, e->fromLen, e->ssid);
        *o = 0;
        am_line(1, buf);
        am_text_rows(2, e ? e->text : "", e ? e->len : 0);
        am_line(5, "UP/DN scroll");
        am_line(6, e ? "MENU reply # new" : "# new EXIT back");
#ifdef APRSMSG_DIAG
    } else {
#ifdef APRSMSG_DIAG
        /* Diag v3, * cycles variant 0-5 (counters reset):
         * line0: D<variant> sNN aNN wNN  sync/almost-full/FIFO words
         * line1: oNN fNN r-108          frames/FCS fail/RSSI dBm
         * line2: iXXXX pNN cNN          REG_02 OR-latch hex,
         *        poll count mod 100 (loop alive), carrier polls
         *        (RSSI > -100 dBm) mod 100
         * Own+Dest rows replaced; Dest value is in the profile. */
        {
            const uint8_t vals[5] = {
                am_diag_sync, am_diag_full, (uint8_t)am_diag_words,
                am_diag_frames, am_diag_fcsfail };
            const char labels[6] = "sawof";
            for (uint8_t line = 0; line < 2u; line++) {
                char *o = buf;
                if (!line) { *o++ = 'D'; *o++ = (char)('0' + am_diag_variant);
                             *o++ = ' '; }
                for (uint8_t i = 0; i < 3u; i++) {
                    uint8_t idx = (uint8_t)(line * 3u + i);
                    if (idx < 5u) {
                        *o++ = labels[idx];
                        o = am_put2(o, (uint8_t)(vals[idx] % 100u));
                        *o++ = ' ';
                    }
                }
                if (line) {
                    int16_t rssi = BK4819_GetRSSI_dBm();
                    *o++ = 'r';
                    if (rssi < 0) { *o++ = '-'; rssi = (int16_t)-rssi; }
                    if (rssi >= 100) { *o++ = '1'; rssi = (int16_t)(rssi - 100); }
                    o = am_put2(o, (uint8_t)rssi);
                }
                *o = 0;
                am_line(line, buf);
            }
            {
                char *o = buf;
                *o++ = 'i';
                for (int8_t sh = 12; sh >= 0; sh = (int8_t)(sh - 4)) {
                    uint8_t d = (uint8_t)((am_diag_irq >> sh) & 0xFu);
                    *o++ = (char)(d < 10u ? '0' + d : 'A' + (int)d - 10);
                }
                *o++ = ' '; *o++ = 'p';
                o = am_put2(o, (uint8_t)(am_diag_polls % 100u));
                *o++ = ' '; *o++ = 'c';
                o = am_put2(o, (uint8_t)(am_diag_carrier % 100u));
                /* readback pair, alternating each redraw phase */
                *o++ = ' ';
                uint16_t rb = am_diag_phase ? am_diag_afmax
                                            : am_diag_reg0b;
                *o++ = am_diag_phase ? 'A' : 'b';
                for (int8_t sh = 12; sh >= 0; sh = (int8_t)(sh - 4)) {
                    uint8_t d = (uint8_t)((rb >> sh) & 0xFu);
                    *o++ = (char)(d < 10u ? '0' + d : 'A' + (int)d - 10);
                }
                *o = 0;
                am_line(2, buf);
            }
        }
#else
        am_line(0, "APRS MSG");
#endif
        for (uint8_t i = 0; i < AM_ITEM_COUNT; i++) {
            char *o = buf;
            *o++ = (i == s->item) ? '>' : ' ';
            o = am_put(o, am_item_names[i]);
            *o++ = ' ';
            switch (i) {
            case AM_ITEM_OWN:
                o = s->p.ownLen ? am_put_call(o, s->p.own, s->p.ownLen, s->p.ownSsid)
                                : am_put(o, "-");
                break;
            case AM_ITEM_DST:
                o = s->p.dstLen ? am_put_call(o, s->p.dst, s->p.dstLen, s->p.dstSsid)
                                : am_put(o, "-");
                break;
            case AM_ITEM_PATH: o = am_put(o, am_path_names[s->p.path]); break;
            case AM_ITEM_LEVEL: {
                uint8_t v = s->p.level;
                if (v >= 100u) { *o++ = '1'; v = (uint8_t)(v - 100u); }
                o = am_put2(o, v);
                break;
            }
            case AM_ITEM_TWIST:
                if (s->p.twist < 0) { *o++ = '-'; *o++ = (char)('0' - s->p.twist); }
                else *o++ = (char)('0' + s->p.twist);
                break;
            case AM_ITEM_NUM: o = am_put2(o, s->p.num); break;
            case AM_ITEM_MSG: {
                uint8_t n = s->p.msgLen > 9u ? 9u : s->p.msgLen;
                memcpy(o, s->p.msg, n); o += n;
                if (s->p.msgLen > 9u) *o++ = '~';
                break;
            }
            default: break;
            }
            *o = 0;
#ifdef APRSMSG_DIAG
            if (i < 2u) continue;
#endif
            if (i < 6u)
                am_line((uint8_t)(1u + i), buf);
            else if (i == s->item)
                am_line(6, buf);   /* Message/SEND share the bottom line */
        }
        if (s->item < 6u) {
            char *o = buf;
            if (s->note[0]) o = am_put(o, s->note);
            else if (s->ackState == AM_ACK_WAIT) {
                o = am_format_wait(o, s->ackNum, s->txCount);
            } else if (s->ackState == AM_ACK_OK || s->ackState == AM_ACK_REJ ||
                       s->ackState == AM_ACK_GAVEUP) {
                o = am_put(o, s->ackState == AM_ACK_OK ? "ACK " :
                              s->ackState == AM_ACK_REJ ? "REJ " : "no ack ");
                o = am_put2(o, s->ackNum);
            } else if (s->ackState == AM_ACK_BCAST) {
                o = am_put(o, "bcast sent");
            } else o = am_put(o, "PTT send * inbox");
            *o = 0;
            am_line(6, buf);
        }
    }
#else
    }
#endif
    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
    s->dirty = false;
}

static bool am_tx_allowed(void)
{
    return am_active && gCurrentFunction != FUNCTION_TRANSMIT;
}

static bool am_transmit_msg(am_state_t *s)
{
#ifdef APRSMSG_DIAG
    (void)s; return false;   /* diag build never keys TX */
#endif
    if (s->txCount >= AM_MAX_TX || !am_tx_allowed()) return false;
    s->txCount++;
    bool ok = am_transmit(&s->p, s->sentFrm, s->sentLen);
    am_rx_arm();
    s->blankUntil = am_now_ms() + AM_KEY_BLANK_MS;
    s->dirty = true;
    return ok;
}

static void am_start_send(am_state_t *s)
{
    if (!am_profile_sendable(&s->p)) {
        strcpy(s->note, "set Own/Msg");
        s->dirty = true;
        return;
    }
    if (!am_tx_allowed()) {
        strcpy(s->note, "TX denied");
        s->dirty = true;
        return;
    }
    const bool bcast = am_dst_broadcast(&s->p);
    s->p.num = am_clamp_num(s->p.num);
    /* No ApDst: broadcast to ALL, unnumbered (a {NN would invite
     * acks), single TX, no ack wait/retry. Path as configured. */
    s->sentLen = bcast
        ? am_build_frame(&s->p, "ALL", 3, 0,
                         s->p.msg, s->p.msgLen, 0, s->sentFrm)
        : am_build_frame(&s->p, s->p.dst, s->p.dstLen, s->p.dstSsid,
                         s->p.msg, s->p.msgLen, s->p.num, s->sentFrm);
    s->ackNum = s->p.num;
    if (!bcast) {
        s->p.num = (uint8_t)(s->p.num >= 99u ? 1u : s->p.num + 1u);
        am_save(&s->p);
    }
    s->txCount = 0;
    s->note[0] = 0;
    if (!am_transmit_msg(s)) {
        strcpy(s->note, "TX failed");
        s->dirty = true;
        return;
    }
    if (bcast) {
        s->ackState = AM_ACK_BCAST;
        s->dirty = true;
        return;
    }
    uint32_t now = am_now_ms();
    s->ackState = AM_ACK_WAIT;
    s->retryAt = now + AM_RETRY_MS;
    s->giveUpAt = now + AM_GIVEUP_MS;
    s->dirty = true;
}

static uint8_t am_snapRxCode, am_snapTxCode, am_snapComp, am_snapBw;

/* One tone of the SetEOT sequence (400/400/500/600 Hz).
 * Register diff vs FM path (UI_MAIN_TimeSlice500ms ->
 * AUDIO_PlayBeep), Fei 2026-12-16: FM EOT clip tiny, APRS
 * much louder, still loud at reduced peak (4d36f32) -- so
 * not saturation, it is state/transients. Differences found:
 * FM pre-tone: amp OFF since squelch close (SetupRegisters),
 * AF=MUTE, REG_48 full FM gains already, REG_30 RX full,
 * FSK off, REG_70=0, gEnableSpeaker=false, FOREGROUND.
 * APRS pre-tone: amp ON, AF=FM live, REG_48 gains zero,
 * FSK engine running (REG_58/59/5A-5E, REG_70 FSK word,
 * REG_71/72 mark/space), DTMF on, RECEIVE, speaker true.
 * Tone writes were already stock-identical except reduced
 * REG_48/REG_70 peak. After tone FM: REG_71 restored amp
 * off, amp stays OFF (gEnableSpeaker false). APRS: am_rx_arm
 * turned amp ON before its REG_70/71/72/58/59 writes, so
 * switching reached speaker every tone.
 * 36f6cb8 matched that state, amp on last in arm -- Fei:
 * still clipping louder than FM. Remaining diffs: DTMF
 * decoder on, filter forced wide + compander forced off
 * (snapshot holds FM values), FUNCTION_RECEIVE, FSK regs.
 * Hypothesis: one of those DSP blocks switching/settling
 * is the transient. This build: DTMF off, FM filter +
 * compander restored around the tone, 100 ms amp-off
 * settles before/after; wide/comp-off/DTMF-on restored
 * amp-off before re-arm. Full FM peak kept (reduced peak
 * falsified saturation). No TX: PA never enabled. */
void APP_AprsEotTone(uint16_t freq)
{
#ifdef APRSMSG_DIAG
    (void)freq;   /* diag builds stay silent: counters only */
#else
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode)
        BK1080_Mute(true);
#endif
    AUDIO_AudioPathOff();          /* FM: already off */
    BK4819_SetAF(BK4819_AF_MUTE);  /* FM idle state */
    BK4819_WriteRegister(BK4819_REG_59, 0);  /* FSK off */
    BK4819_WriteRegister(BK4819_REG_58, 0);
    BK4819_DisableDTMF();
    BK4819_SetFilterBandwidth((BK4819_FilterBandwidth_t)am_snapBw, false);
    BK4819_SetCompander(am_snapComp >= 2u ? am_snapComp : 0u);
    BK4819_WriteRegister(BK4819_REG_48, (uint16_t)(
        (11u << 12) | ((uint16_t)gEeprom.VOLUME_GAIN << 4) |
        gEeprom.DAC_GAIN));        /* full FM gains, amp off */
    SYSTEM_DelayMs(100);           /* amp-off settle */
    BK4819_WriteRegister(BK4819_REG_70, BK4819_REG_70_ENABLE_TONE1 |
        (1u << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN)); /* stock */
    BK4819_PlayTone(freq, true);   /* mute, AF beep, REG_70 gain 28 */
    SYSTEM_DelayMs(2);
    AUDIO_AudioPathOn();
    SYSTEM_DelayMs(60);            /* stock muted settle */
    BK4819_ExitTxMute();
    SYSTEM_DelayMs(30);            /* stock SetEOT tone length */
    BK4819_EnterTxMute();
    SYSTEM_DelayMs(20);
    AUDIO_AudioPathOff();
    SYSTEM_DelayMs(5);
    BK4819_TurnsOffTones_TurnsOnRX();
    BK4819_SetFilterBandwidth(BK4819_FILTER_BW_WIDE, false);
    BK4819_SetCompander(0);
    SYSTEM_DelayMs(100);           /* amp-off settle */
    am_rx_arm();                   /* FSK+DTMF re-arm, amp on last */
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode && !gMute)
        BK1080_Mute(false);
#endif
#endif /* APRSMSG_DIAG */
}

static void am_on_rx(am_state_t *s, const am_rx_t *r)
{
    if (r->kind == AM_RX_ACK || r->kind == AM_RX_REJ) {
        if (s->ackState == AM_ACK_WAIT && r->num == s->ackNum &&
            am_eq_call(r->src, r->srcLen, s->p.dst, s->p.dstLen)) {
            s->ackState = (r->kind == AM_RX_ACK) ? AM_ACK_OK : AM_ACK_REJ;
            s->dirty = true;
        }
        return;
    }
    if (r->kind != AM_RX_MSG) return;
    uint8_t in = am_inbox_push(&s->inbox, r);
    bool dup = in != AM_IN_STORED;
    if (in == AM_IN_IGNORE) return;   /* full+unread, unnumbered */
    if (!dup && s->inboxView) {
        /* Arrival while inbox open: stay in the inbox, show the
         * new message (newest), only it counts read. */
        s->inboxSel = 0;
        am_inbox_mark_read_at(&s->inbox, 0);
    }
    s->dirty = true;
#ifndef APRSMSG_DIAG
    if (!dup) {
        /* New message only: APRS screen foreground, then the
         * SetEOT sequence (beeps and/or green blink per setting;
         * SetEOT = 0 stays silent). ACK/REJ/duplicate never switch
         * screens or trigger it. MENU is not yanked. The sequence
         * runs from the 500 ms timeslice, so auto-ack timing and
         * RX are not blocked here. */
#ifdef ENABLE_FMRADIO
        if (gFmRadioMode && gScreenToDisplay == DISPLAY_FM &&
            !s->inboxView) {
            GUI_SelectNextDisplay(DISPLAY_MAIN);
        }
#endif
#ifdef ENABLE_FEAT_F4HWN
        if (gSetting_set_eot > 0) {
            RxBlinkLed = 2;
            RxBlinkLedCounter = 0;
        }
#endif
    }
#else
    (void)dup;
#endif
    if (!r->num || r->bcast) return;   /* broadcast: never ack/rej */
    uint32_t now = am_now_ms();
    if (s->ackedAt && r->num == s->ackedNum && r->srcSsid == s->ackToSsid &&
        am_eq_call(r->src, r->srcLen, s->ackTo, s->ackToLen) &&
        (int32_t)(now - s->ackedAt) < (int32_t)AM_ACK_DEDUP_MS)
        return;
    memcpy(s->ackTo, r->src, r->srcLen);
    s->ackToLen = r->srcLen;
    s->ackToSsid = r->srcSsid;
    s->ackPendNum = (uint8_t)(r->num |
        (in == AM_IN_REJ ? 0x80u : 0u));   /* rejNN when full+unread */
    uint32_t at = now + AM_ACK_DELAY_MS;
    if (s->ackedAt && (int32_t)(at - s->ackedAt) < (int32_t)AM_ACK_RATE_MS)
        at = s->ackedAt + AM_ACK_RATE_MS;
    s->ackAt = at;
}

static bool am_due(uint32_t now, uint32_t at, uint32_t defer, bool busy)
{
    int32_t d = (int32_t)(now - at);
    return d >= 0 && (!busy || d >= (int32_t)defer);
}

static void am_house(am_state_t *s, bool busy)
{
    uint32_t now = am_now_ms();
    if (s->sendReqAt && am_due(now, s->sendReqAt, AM_SEND_DEFER_MS, busy)) {
        s->sendReqAt = 0;
        am_start_send(s);
    }
    if (s->ackAt && am_due(now, s->ackAt, AM_ACK_DEFER_MS, busy)) {
        bool fresh = (int32_t)(now - s->ackAt) < (int32_t)AM_ACK_DEFER_MS;
        s->ackAt = 0;
        /* Auto-ack needs only a valid Own: empty ApDst (broadcast
         * mode) must not stop acking a directed message to us. */
        if (fresh && am_profile_valid(&s->p) && s->p.ownLen &&
            am_tx_allowed()) {
            char ack[6] = "ack";
            if (s->ackPendNum & 0x80u) memcpy(ack, "rej", 3);
            am_put2(ack + 3, (uint8_t)(s->ackPendNum & 0x7Fu));
            uint8_t frame[AM_FRAME_MAX];
            uint8_t n = am_build_frame(&s->p, s->ackTo, s->ackToLen,
                                       s->ackToSsid, ack, 5, 0, frame);
#ifdef APRSMSG_DIAG
            (void)n; if (false) {
#else
            if (am_transmit(&s->p, frame, n)) {
#endif
                s->ackedNum = (uint8_t)(s->ackPendNum & 0x7Fu);
                s->ackedAt = am_now_ms();
            }
            am_rx_arm();
            s->blankUntil = am_now_ms() + AM_KEY_BLANK_MS;
            s->dirty = true;
        }
    }
    if (s->ackState == AM_ACK_WAIT) {
        uint8_t d = am_retry_decision(now, s->retryAt, s->giveUpAt,
                                      s->txCount, busy);
        if (d == AM_RETRY_GIVEUP) {
            s->ackState = AM_ACK_GAVEUP;
            s->dirty = true;
        } else if (d == AM_RETRY_TX) {
            if (am_transmit_msg(s))
                s->retryAt = am_now_ms() + AM_RETRY_MS;
            else
                s->retryAt = now + 5000u;
        }
    }
}

/* ---- editor ---- */
static void am_edit_open(am_state_t *s)
{
    s->backup = s->p;
    s->editDone = false;
    s->note[0] = 0;
    s->tap.pend = false;
    s->cursor = 0;
    if (s->item == AM_ITEM_MSG) {
        memcpy(s->edit, s->p.msg, s->p.msgLen);
        s->editLen = s->p.msgLen;
        s->editMax = AM_MSG_MAX;
        s->mode = 0;
    } else {
        const bool own = s->item == AM_ITEM_OWN;
        char *o = am_put_call(s->edit,
                              own ? s->p.own : s->p.dst,
                              own ? s->p.ownLen : s->p.dstLen,
                              own ? s->p.ownSsid : s->p.dstSsid);
        s->editLen = (uint8_t)(o - s->edit);
        s->editMax = AM_CALL_MAX + 3u;
        s->mode = 0;
    }
    s->cursor = s->editLen;
    s->screen = AM_SCR_EDIT;
    s->dirty = true;
}

static bool am_edit_commit(am_state_t *s)
{
    if (s->item == AM_ITEM_MSG) {
        memcpy(s->p.msg, s->edit, s->editLen);
        s->p.msgLen = s->editLen;
    } else {
        const bool own = s->item == AM_ITEM_OWN;
        char call[AM_CALL_MAX];
        uint8_t len, ssid;
        if (!am_parse_station(s->edit, s->editLen, call, &len, &ssid)) {
            strcpy(s->note, "bad CALL-SSID");
            s->dirty = true;
            return false;
        }
        memcpy(own ? s->p.own : s->p.dst, call, len);
        if (own) { s->p.ownLen = len; s->p.ownSsid = ssid; }
        else     { s->p.dstLen = len; s->p.dstSsid = ssid; }
    }
    am_save(&s->p);
    s->screen = AM_SCR_MAIN;
    s->note[0] = 0;
    s->dirty = true;
    s->editDone = true;
    return true;
}

static void am_edit_key(am_state_t *s, KEY_Code_t key, bool pressed, uint32_t now)
{
    if (!pressed) {
        am_tap_release(&s->tap, now);
        return;
    }
    s->note[0] = 0;
    if (key == KEY_EXIT) {
        s->p = s->backup;
        s->screen = AM_SCR_MAIN;
        s->dirty = true;
        return;
    }
    if (key == KEY_MENU) { am_edit_commit(s); return; }
    if (key == KEY_STAR) {
        if (s->item == AM_ITEM_MSG)
            s->mode = (uint8_t)((s->mode + 1u) % 3u);   /* ABC/abc/123 */
        else
            s->mode = s->mode == 2 ? 0 : 2;             /* ABC/123 toggle */
        s->dirty = true;
        return;
    }
    if (key == KEY_F) {                     /* backspace */
        s->tap.pend = false;
        if (s->cursor > 0) {
            memmove(s->edit + s->cursor - 1, s->edit + s->cursor,
                    (size_t)(s->editLen - s->cursor));
            s->cursor--;
            s->editLen--;
        }
        s->dirty = true;
        return;
    }
    if (key == KEY_UP || key == KEY_DOWN) {
        s->tap.pend = false;
        if (key == KEY_UP)
            s->cursor = s->cursor ? (uint8_t)(s->cursor - 1u) : s->editLen;
        else
            s->cursor = s->cursor < s->editLen ? (uint8_t)(s->cursor + 1u) : 0;
        s->dirty = true;
        return;
    }
    if (key > KEY_9) return;
    if (s->item != AM_ITEM_MSG && key == KEY_0) return;  /* no space in call */
    if (!am_tap_is_cycle(&s->tap, (uint8_t)key, s->mode) &&
        s->editLen >= s->editMax)
        return;
    char c;
    if (am_tap_press(&s->tap, (uint8_t)key, s->mode, now, &c) ==
        AM_TAP_CYCLE) {
        s->edit[s->cursor - 1u] = c;
    } else {
        memmove(s->edit + s->cursor + 1, s->edit + s->cursor,
                (size_t)(s->editLen - s->cursor));
        s->edit[s->cursor] = c;
        s->cursor++;
        s->editLen++;
    }
    s->dirty = true;
}

#ifdef APRSMSG_DIAG
static void am_main_key(am_state_t *s, KEY_Code_t key, uint32_t now)
{
    s->note[0] = 0;
    if (key == KEY_EXIT) {
        if (s->screen == AM_SCR_INBOX) { s->screen = AM_SCR_MAIN; s->dirty = true; }
        else s->running = false;
        return;
    }
    if (s->screen == AM_SCR_INBOX) {
        if (key == KEY_6 || key == KEY_MENU) {
            s->screen = AM_SCR_MAIN;
            s->dirty = true;
        }
        return;
    }
    switch (key) {
#ifdef APRSMSG_DIAG
    case KEY_STAR:
        am_diag_variant = (uint8_t)((am_diag_variant + 1u) % 6u);
        am_diag_irq = am_diag_words = am_diag_polls = am_diag_carrier =
            am_diag_reg0b = am_diag_afmax = 0;
        am_diag_sync = am_diag_full = am_diag_fin =
            am_diag_frames = am_diag_fcsfail = 0;
        s->capturing = false;
        am_rx_arm();
        break;
#endif
    case KEY_UP:
        s->item = s->item ? (uint8_t)(s->item - 1u) : AM_ITEM_COUNT - 1u;
        break;
    case KEY_DOWN:
        s->item = (uint8_t)((s->item + 1u) % AM_ITEM_COUNT);
        break;
    case KEY_6:
        s->screen = AM_SCR_INBOX;
        break;
    case KEY_PTT:
    case KEY_MENU:
        if (key == KEY_MENU && s->item != AM_ITEM_SEND) {
            if (s->item == AM_ITEM_OWN || s->item == AM_ITEM_DST ||
                s->item == AM_ITEM_MSG) {
                am_edit_open(s);
                return;
            }
            /* value rows: MENU steps forward, UP/DOWN handled below */
            switch (s->item) {
            case AM_ITEM_PATH:  s->p.path = (uint8_t)((s->p.path + 1u) & 3u); break;
            case AM_ITEM_LEVEL:
                s->p.level = s->p.level >= 124u ? 10u : (uint8_t)(s->p.level + 4u);
                break;
            case AM_ITEM_TWIST:
                s->p.twist = s->p.twist >= 8 ? -4 : (int8_t)(s->p.twist + 1);
                break;
            case AM_ITEM_NUM:
                s->p.num = s->p.num >= 99u ? 1u : (uint8_t)(s->p.num + 1u);
                break;
            default: break;
            }
            am_save(&s->p);
            break;
        }
        if ((int32_t)(now - s->blankUntil) < 0) return;
        if (s->ackState == AM_ACK_WAIT) {
            if (s->txCount < AM_MAX_TX) s->retryAt = now;
        } else {
            s->sendReqAt = now | 1u;
        }
        break;
    default:
        return;
    }
    s->dirty = true;
}

#endif /* APRSMSG_DIAG */

/* ================= integrated APRS mode =================
 * APRS is a Mode like FM/AM/USB: main screen stays (top = TX VFO
 * frequency/icons, mode indicator APRS, bottom pages 4-6 = APRS
 * info), RX runs as a 10 ms background task, config is in MENU.
 * Modem/RX/TX code above is unchanged from the proven modal build;
 * only the loop that drives it moved into the main loop. FSK IRQ
 * bits are latched by CheckRadioInterrupts (same REG_0C/REG_02
 * protocol) and consumed here, so nothing steals them. */
static am_state_t am_s;
static bool am_loaded;
static bool am_pending;
static int8_t am_pending_edit = -1;
static bool am_pending_inbox;
static ModulationMode_t am_prevMod = MODULATION_FM;


static void am_redraw(void) { gUpdateDisplay = true; gUpdateStatus = true; }
static void am_ensure_loaded(void)
{
    if (!am_loaded) {
        memset(&am_s, 0, sizeof(am_s));
        am_load(&am_s.p);
        am_loaded = true;
    }
}

void APP_RequestAprsMsg(unsigned prevModulation)
{
    if (prevModulation < MODULATION_UKNOWN &&
        prevModulation != MODULATION_APRS)
        am_prevMod = (ModulationMode_t)prevModulation;
    am_pending = true;
}
/* Boot: queue APRS entry (main loop runs it via APP_RunAprsMsg,
 * landing on the APRS main screen listening) when APRS was
 * persisted, or by default on a fresh/factory radio with no
 * valid profile yet. Choosing FM in MENU saves a valid profile
 * with persist cleared, so that choice sticks across reboots. */
void APP_AprsBootCheck(void)
{
    uint8_t prev = 0;
    am_ensure_loaded();
    if (am_boot_into_aprs(am_persist, am_profile_loaded)) {
        am_persist_decode(am_persist, &prev);
        am_prevMod = (ModulationMode_t)prev;
        /* Menu/screen read Modulation: mark APRS now so they agree
         * before entry runs, and am_enter keeps am_prevMod. */
        gTxVfo->Modulation = MODULATION_APRS;
        am_pending = true;
    }
}
bool APP_AprsActive(void) { return am_active; }
void APP_AprsIrqBits(uint16_t raw) { am_irq_latch |= raw; }

/* Park on TX VFO and force the proven modem RF state. Snapshot only
 * on first entry; reconfigure re-applies without touching it. */
static void am_force_rf(bool snapshot)
{
    gScheduleDualWatch = false;
    gDualWatchCountdown_10ms = 0;
    gDualWatchActive = false;
    gEeprom.RX_VFO = gEeprom.TX_VFO;
    gTxVfo = &gEeprom.VfoInfo[gEeprom.TX_VFO];
    gRxVfo = gTxVfo;
    gCurrentVfo = gTxVfo;
    gRxVfoIsActive = true;
    if (snapshot) {
        am_snapRxCode = gRxVfo->freq_config_RX.CodeType;
        am_snapTxCode = gRxVfo->freq_config_TX.CodeType;
        am_snapComp = gRxVfo->Compander;
        am_snapBw = gRxVfo->CHANNEL_BANDWIDTH;
    }
    gRxVfo->Modulation = MODULATION_APRS;
    gRxVfo->freq_config_RX.CodeType = CODE_TYPE_OFF;
    gRxVfo->freq_config_TX.CodeType = CODE_TYPE_OFF;
    gRxVfo->Compander = 0;
    gRxVfo->CHANNEL_BANDWIDTH = BANDWIDTH_WIDE;
    gRxIdleMode = false;
    BK4819_RX_TurnOn();
    RADIO_SetupRegisters(true);
    RADIO_SetModulation(MODULATION_FM);
    am_rx_arm();   /* FUNCTION_RECEIVE + AF FM + amp on, gains zero */
}

static void am_enter(void)
{
    am_ensure_loaded();
    if (am_active) return;
    if (gTxVfo->Modulation != MODULATION_APRS)
        am_prevMod = gTxVfo->Modulation;
    am_active = true;
    /* APRS survives reboot until Mode is changed away in MENU. */
    am_persist = am_persist_encode((uint8_t)am_prevMod);
    am_save(&am_s.p);
    g_SquelchLost = false;  /* no stale squelch-open icon on entry;
                             * squelch IRQ sets it on real carrier */
    am_background = true;
    am_irq_latch = 0;
    am_s.capturing = false;
    am_captureSince = 0;
    am_greenHold = am_busySlots = 0;
    am_greenOn = false;   /* am_force_rf/RADIO_SetupRegisters: off */
    am_greenResync = 0;
    /* Broadcast playing in FM mode keeps playing in the
     * background on APRS entry; am_force_rf leaves BK1080 alone. */
    am_force_rf(true);
    am_redraw();
}

void APP_AprsExit(void)
{
    if (!am_active) return;
    am_active = false;
    am_persist = 0;   /* Mode changed away: no reboot into APRS */
    am_save(&am_s.p);
    am_background = false;
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode)
        FM_TurnOff();   /* Mode change away: broadcast off cleanly */
#endif
    am_rx_stop();
    BK4819_RX_TurnOn();   /* guarantee TX link off */
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    am_greenHold = am_busySlots = 0;
    am_greenOn = false;
    am_greenResync = 0;
    am_captureSince = 0;
    am_redOn = false;   /* unread flash stops outside APRS mode */
    am_redResync = 0;
    gRxVfo->Modulation = am_prevMod;
    gRxVfo->freq_config_RX.CodeType = am_snapRxCode;
    gRxVfo->freq_config_TX.CodeType = am_snapTxCode;
    gRxVfo->Compander = am_snapComp;
    gRxVfo->CHANNEL_BANDWIDTH = am_snapBw;
    RADIO_SetupRegisters(true);
    RADIO_SetModulation(am_prevMod);
    am_redraw();
}

void APP_AprsReconfigure(void)
{
    if (am_active) am_force_rf(false);
}

bool APP_AprsPtt(void)
{
    if (!am_active) return false;
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode && gScreenToDisplay == DISPLAY_FM) {
        /* PTT on the broadcast screen: broadcast off, APRS screen,
         * no accidental send and no voice TX. Next PTT sends. */
        FM_TurnOff();
        am_force_rf(false);   /* re-arm APRS RX */
        gRequestDisplayScreen = DISPLAY_MAIN;
        return true;
    }
#endif
    am_ensure_loaded();
    uint32_t now = am_now_ms();
    if ((int32_t)(now - am_s.blankUntil) >= 0) {
        if (am_s.ackState == AM_ACK_WAIT) {
            if (am_s.txCount < AM_MAX_TX) am_s.retryAt = now;
        } else {
            am_s.sendReqAt = now | 1u;
        }
    }
    return true;
}

/* One RX/housekeeping step; shared by background task and the text
 * editor loop (which blocks the main loop, so it polls REG_02
 * itself: am_background false there). */
static void am_step(bool txDefer)
{
    am_state_t *s = &am_s;
    uint16_t mask = BK4819_ReadRegister(BK4819_REG_3F);
    if ((mask & AM_RX_IRQ_MASK) != AM_RX_IRQ_MASK)
        BK4819_WriteRegister(BK4819_REG_3F,
                             (uint16_t)(mask | AM_RX_IRQ_MASK));
    bool busy = false;
    uint16_t done = am_rx_poll(&s->hdlc, &busy, &s->capturing,
                               &s->captureStart);
    if (done) {
        am_rx_t r;
        am_parse_frame(&s->p, s->hdlc.buf, done, &r);
        am_on_rx(s, &r);
    }
    if (s->capturing &&
        (int32_t)(am_now_ms() - s->captureStart) > 300) {
        s->capturing = false;
        uint16_t done2 = am_rx_drain(&s->hdlc, 8);
        if (done2) {
            am_rx_t r;
            am_parse_frame(&s->p, s->hdlc.buf, done2, &r);
            am_on_rx(s, &r);
        }
        am_rx_arm();
    }
    /* Absolute capture cap: the 300 ms inactivity timeout above
     * is refreshed by any FSK IRQ, and open-squelch noise can
     * sync the engine (flag-run pattern in random demod output)
     * then keep the FIFO interrupting indefinitely -- capturing
     * never ends, busy never drops, green sticks on with nothing
     * received (Fei 2026-12-17), and TX deferral sticks with it.
     * A real frame is bounded by the 240-byte engine FIFO
     * (~1.6 s at 1200 baud), so 2.5 s of continuous capture is
     * noise: drain, re-arm, start over. */
    if (s->capturing) {
        if (!am_captureSince)
            am_captureSince = am_now_ms() | 1u;
        else if ((int32_t)(am_now_ms() - am_captureSince) > 2500) {
            s->capturing = false;
            am_captureSince = 0;
            busy = false;
            uint16_t done3 = am_rx_drain(&s->hdlc, 8);
            if (done3) {
                am_rx_t r;
                am_parse_frame(&s->p, s->hdlc.buf, done3, &r);
                am_on_rx(s, &r);
            }
            am_rx_arm();
        }
    } else {
        am_captureSince = 0;
    }
    /* Green = actual RX only, debounced like the K1, and
     * carrier-qualified: capture alone is not reception (noise
     * sync above), so require the stock squelch-open flag
     * (g_SquelchLost, set by the squelch IRQ even in APRS; the
     * same flag that gates the antenna icon). A weak frame below
     * squelch threshold still decodes/acks, it just does not
     * light green. Hold ~300 ms past carrier/capture end. */
    if (busy && g_SquelchLost) {
        if (++am_busySlots >= 4u)
            am_greenHold = 30u;
    } else {
        am_busySlots = 0;
        if (am_greenHold)
            am_greenHold--;
    }
    am_house(s, busy || txDefer);
    /* Green arbitration: am_step is the only green writer in
     * APRS mode (EOT step no longer writes the GPIO here; it
     * only advances the phase). Write on change plus forced
     * re-drive every ~1 s, same latch guard as red below: any
     * green-on from outside (squelch IRQ race on mode entry,
     * EOT/FM leftovers) is bounded to 1 s. After am_house so a
     * TX burst in this step (green off in teardown) is final. */
    bool wantGreen = am_led_green(
        am_greenHold != 0,
        am_eot_green_phase(gSetting_set_eot, RxBlinkLed,
                           RxBlinkLedCounter));
    if (wantGreen != am_greenOn || !am_greenResync) {
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, wantGreen);
        am_greenOn = wantGreen;
        am_greenResync = 100u;   /* 100 steps x 10 ms */
    } else {
        am_greenResync--;
    }
    /* Red LED: TX solid / unread slow flash / off (am_led_red).
     * Driven from here every 10 ms (background task and modal
     * loops both call am_step), after am_house so a TX burst in
     * this step has already unkeyed. Write on change, plus a
     * forced re-drive every ~1 s: Fei saw red stuck on with no
     * reception, and no code path leaves it on (every red-on in
     * am_transmit/FUNCTION_Transmit is paired with red-off in
     * teardown/RADIO_SetupRegisters), so a latch from outside
     * these paths is bounded to 1 s instead of sticking. */
    {
        bool want = am_led_red(
            gCurrentFunction == FUNCTION_TRANSMIT,
            wantGreen,
            am_inbox_any_unread(&s->inbox), am_now_ms());
        if (want != am_redOn || !am_redResync) {
            BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, want);
            am_redOn = want;
            am_redResync = 100u;   /* 100 steps x 10 ms */
        } else {
            am_redResync--;
        }
    }
#ifdef ENABLE_FMRADIO
    /* Broadcast scan tuning turns the speaker amp off between
     * steps; APRS RX state is amp on + gains zero, so hold it on
     * while the broadcast screen is foreground. */
    if (gFmRadioMode && gScreenToDisplay == DISPLAY_FM) {
        AUDIO_AudioPathOn();
        gEnableSpeaker = true;
    }
#endif
    /* Modal inbox/editor loops redraw from s->dirty themselves;
     * consuming it here (and queueing a main-screen update the
     * blocked main loop runs on exit) left the inbox stale on
     * arrival and the new message only appeared back on main
     * (Fei 2026-12-17). Only the non-modal screen consumes it. */
    if (s->screen == AM_SCR_MAIN) {
        if (s->dirty && gScreenToDisplay == DISPLAY_MAIN)
            gUpdateDisplay = true;
        s->dirty = false;
    }
}

void APP_AprsTask(void)
{
    /* Consume pending entry/edit in the 10 ms task, not only on a
     * keypress: boot-persisted APRS has no key to trigger it. */
    if (am_pending) {
        APP_RunAprsMsg();
        gRequestDisplayScreen = DISPLAY_MAIN;
        am_redraw();
    }
    if (!am_active) return;
    /* RX keeps running in MENU and under broadcast FM. TX (send/
     * ack/retry) defers only in MENU, so it never keys under the
     * menu; with background broadcast it transmits normally and
     * the broadcast resumes after the burst (see am_transmit). */
    am_step(gScreenToDisplay == DISPLAY_MENU);
}

/* * opens the full-screen inbox (modal: digits cannot change
 * frequency, MENU reply, # compose new, EXIT back). Stock *
 * DTMF-input/scan is already inhibited in APRS. The modal loop
 * runs from the 10 ms task via APP_RunAprsMsg, like the editor. */
bool APP_AprsInboxKey(unsigned key)
{
    if (!am_active || key != KEY_STAR) return false;
    am_pending_inbox = true;
    am_pending = true;
    return true;
}

/* Main-screen bottom, pages 3-6 (page 3 is the empty centre band
 * in main-only layout; FRAME_LINES is 7, there is no page 7):
 * own>dest / message line 1 / message line 2 / path+status
 * (signal line removed, Fei 2026-12-16). Pages 3-6 cleared
 * here; every line at
 * most 18 chars, so nothing spills into the line below and no
 * stale pixels survive. */
void APP_AprsDrawBottom(void)
{
    am_ensure_loaded();
    am_state_t *s = &am_s;
    char buf[24];
    memset(gFrameBuffer[3], 0, 4u * sizeof(gFrameBuffer[3]));
    const am_inbox_msg_t *e = s->inbox.count ?
        am_inbox_at(&s->inbox, 0) : NULL;
    am_line(3, am_format_own_dst(buf, &s->p));
    char l2[24];
    am_format_msg_lines(buf, l2, e ? e->from : "", e ? e->fromLen : 0,
                        e ? e->ssid : 0, e ? e->text : "",
                        e ? e->len : 0, s->p.msg, s->p.msgLen);
    am_line(4, buf);
    am_line(5, l2);
    if (s->note[0])
        am_line(6, s->note);
    else
        am_line(6, am_format_path_status(buf, s->p.path, s->ackState,
                                         s->ackNum, s->txCount));
}

/* ---- MENU config ---- */
int APP_AprsCfgGet(uint8_t id)
{
    am_ensure_loaded();
    switch (id) {
    case AM_CFG_PATH:  return am_s.p.path;
    case AM_CFG_LEVEL: return am_s.p.level;
    case AM_CFG_TWIST: return am_s.p.twist + 4;
    case AM_CFG_NUM:   return am_s.p.num;
    default:           return 0;
    }
}
void APP_AprsCfgSet(uint8_t id, int value)
{
    am_ensure_loaded();
    switch (id) {
    case AM_CFG_PATH:  am_s.p.path = (uint8_t)(value & 3); break;
    case AM_CFG_LEVEL:
        am_s.p.level = (uint8_t)(value < 10 ? 10 : value > 126 ? 126 : value);
        break;
    case AM_CFG_TWIST: am_s.p.twist = (int8_t)(value - 4); break;
    case AM_CFG_NUM:   am_s.p.num = am_clamp_num((uint8_t)value); break;
    default: return;
    }
    am_save(&am_s.p);
    if (am_active) gUpdateDisplay = true;
}
void APP_AprsCfgText(uint8_t id, char *buf)
{
    am_ensure_loaded();
    char *o = buf;
    switch (id) {
    case AM_CFG_OWN:
    case AM_CFG_DST: {
        bool own = id == AM_CFG_OWN;
        uint8_t len = own ? am_s.p.ownLen : am_s.p.dstLen;
        o = len ? am_put_call(o, own ? am_s.p.own : am_s.p.dst, len,
                              own ? am_s.p.ownSsid : am_s.p.dstSsid)
                : am_put(o, own ? "-" : "ALL");
        break;
    }
    case AM_CFG_PATH: o = am_put(o, am_path_names[am_s.p.path]); break;
    case AM_CFG_MSG: {
        uint8_t n = am_s.p.msgLen > 12u ? 12u : am_s.p.msgLen;
        memcpy(o, am_s.p.msg, n); o += n;
        if (am_s.p.msgLen > 12u) *o++ = '~';
        break;
    }
    default: break;
    }
    *o = 0;
}
const char *APP_AprsPathName(uint8_t path)
{
    return am_path_names[path & 3u];
}
void APP_AprsCfgEdit(uint8_t id)
{
    am_pending_edit = (int8_t)id;
    am_pending = true;
}

/* Modal loops block the main loop, so APP_TimeSlice500ms never
 * runs inside them: a new message set RxBlinkLed=2 but the SetEOT
 * beeps only played after exit (Fei 2026-12-17, inbox open).
 * Consume the scheduler's 500 ms flag here (same pattern as
 * spectrum.c) and step only the EOT sequence -- the rest of the
 * 500 ms slice stays paused as before, and its RSSI-bar tail must
 * not draw over the modal screen. Triggering is unchanged:
 * am_on_rx sets RxBlinkLed only for a new valid message, never
 * ACK/REJ/duplicate. On exit the main loop resumes the sequence
 * if it is still running. */
static void am_modal_eot_step(void)
{
    if (gNextTimeslice_500ms) {
        gNextTimeslice_500ms = false;
        UI_MAIN_EotStep500ms();
    }
}

#ifdef ENABLE_FLASHLIGHT
/* Flashlight inside the modal loops: step blink/SOS timing (the
 * main loop that normally does it is blocked; ~10 ms per modal
 * iteration) and honour a side key assigned FLASH LIGHT, short
 * or long. MENU-long flashlight is not honoured here -- MENU is
 * reply/commit in the modals. White LED is its own GPIO, no
 * conflict with red/green arbitration in am_step. */
static KEY_Code_t am_side_key = KEY_INVALID;
static uint32_t   am_side_at;
static bool       am_side_long_fired;

static void am_modal_flashlight(KEY_Code_t key, uint32_t now)
{
    gFlashLightBlinkCounter++;
    FlashlightTimeSlice();

    if (key == KEY_SIDE1 || key == KEY_SIDE2) {
        if (am_side_key != key) {
            am_side_key = key;
            am_side_at = now;
            am_side_long_fired = false;
        } else if (!am_side_long_fired &&
                   (uint32_t)(now - am_side_at) >= AM_SIDE_LONG_MS) {
            uint8_t longAct = key == KEY_SIDE1
                ? gEeprom.KEY_1_LONG_PRESS_ACTION
                : gEeprom.KEY_2_LONG_PRESS_ACTION;
            am_side_long_fired = true;
            if (am_side_flash_trigger(0, longAct, ACTION_OPT_FLASHLIGHT,
                                      now - am_side_at, false, false))
                ACTION_FlashLight();
        }
    } else if (am_side_key != KEY_INVALID) {
        uint8_t shortAct = am_side_key == KEY_SIDE1
            ? gEeprom.KEY_1_SHORT_PRESS_ACTION
            : gEeprom.KEY_2_SHORT_PRESS_ACTION;
        if (am_side_flash_trigger(shortAct, 0, ACTION_OPT_FLASHLIGHT,
                                  now - am_side_at, true,
                                  am_side_long_fired))
            ACTION_FlashLight();
        am_side_key = KEY_INVALID;
    }
}
#else
static void am_modal_flashlight(KEY_Code_t key, uint32_t now)
{
    (void)key; (void)now;
}
#endif

/* Modal loop shared by text editor and full-screen inbox:
 * main loop blocked, APRS RX/ack/retry keep running inside. */
static void am_editor_loop(am_state_t *s)
{
    s->running = true;
    BACKLIGHT_TurnOn();
    am_draw(s);
    /* Seed with entry key still down (MENU/#): not a fresh press. */
    KEY_Code_t held = KEYBOARD_Poll();
    bool wasBackground = am_background;
    am_background = false;   /* main loop blocked: poll REG_02 here */
    while (s->running && s->screen == AM_SCR_EDIT) {
        if (am_active) am_step(false);
        am_modal_eot_step();
        KEY_Code_t key = KEYBOARD_Poll();
        uint32_t now = am_now_ms();
        am_modal_flashlight(key, now);
        if (key != held) {
            if (key != KEY_INVALID) am_edit_key(s, key, true, now);
            else am_edit_key(s, held, false, now);
            held = key;
        }
        char tapc;
        uint8_t tapact = am_tap_tick(&s->tap, held != KEY_INVALID,
                                     now, &tapc);
        if (tapact == AM_TAP_LONG)
            s->edit[s->cursor - 1u] = tapc;
        if (tapact != AM_TAP_NONE)
            s->dirty = true;
        if (s->dirty) am_draw(s);
        SYSTEM_DelayMs(10);
    }
    am_background = wasBackground;
    am_irq_latch = 0;
    am_redraw();
}

/* Text editor (Own/Dest/Message from MENU). */
static void am_run_editor(uint8_t id)
{
    am_ensure_loaded();
    am_state_t *s = &am_s;
    s->item = id == AM_CFG_OWN ? AM_ITEM_OWN :
              id == AM_CFG_DST ? AM_ITEM_DST : AM_ITEM_MSG;
    am_edit_open(s);
    am_editor_loop(s);
}

/* Compose: reply (dst = sender) or new (# in inbox: dest editor
 * first). Message editor starts empty, full multi-tap keyboard.
 * MENU commits each stage; final commit sends immediately.
 * EXIT at any stage restores the original profile (dest/message
 * unchanged, nothing sent). Returns true if sent. */
static bool am_compose(const am_inbox_msg_t *reply)
{
    am_state_t *s = &am_s;
    am_profile_t orig = s->p;
    if (reply) {
        memcpy(s->p.dst, reply->from, reply->fromLen);
        s->p.dstLen = reply->fromLen;
        s->p.dstSsid = reply->ssid;
    } else {
        s->item = AM_ITEM_DST;
        am_edit_open(s);
        am_editor_loop(s);
        if (!s->editDone) { s->p = orig; am_save(&s->p); return false; }
    }
    s->item = AM_ITEM_MSG;
    am_edit_open(s);
    s->editLen = 0;
    s->cursor = 0;
    am_editor_loop(s);
    if (!s->editDone || !s->p.msgLen) {
        s->p = orig;
        am_save(&s->p);
        return false;
    }
    am_start_send(s);
    return true;
}

/* Full-screen inbox (* on APRS screen): modal, all keys ours,
 * digits cannot change frequency. UP/DOWN scroll (held repeats),
 * MENU reply to sender, # compose new, EXIT/star back. Only the
 * displayed message counts read; an arrival while open jumps to
 * the new message and stays in the inbox.
 * Send exits to the APRS screen so ACK status is visible. */
static void am_run_inbox(void)
{
    am_ensure_loaded();
    am_state_t *s = &am_s;
    s->inboxView = true;
    s->inboxSel = 0;
    am_inbox_mark_read_at(&s->inbox, 0);   /* displayed = newest */
    s->screen = AM_SCR_INBOX;
    s->dirty = true;
    BACKLIGHT_TurnOn();
    am_draw(s);
    /* Seed with the opening * still down: * is also exit here, an
     * unseeded held closed the inbox on its first poll. */
    KEY_Code_t held = KEYBOARD_Poll();
    uint32_t heldAt = 0;
    bool wasBackground = am_background;
    am_background = false;
    for (;;) {
        if (am_active) am_step(false);
        am_modal_eot_step();
        KEY_Code_t key = KEYBOARD_Poll();
        uint32_t now = am_now_ms();
        am_modal_flashlight(key, now);
        bool act = am_key_press_edge(held, key, KEY_INVALID);
        if (!act && (key == KEY_UP || key == KEY_DOWN) &&
            (int32_t)(now - heldAt) >= 250) {
            act = true;   /* held scroll repeat */
            heldAt = now;
        }
        if (key != held) { held = key; heldAt = now; }
        if (act) {
            if (key == KEY_EXIT || key == KEY_STAR) break;
            if (key == KEY_UP || key == KEY_DOWN) {
                int sel = s->inboxSel + (key == KEY_DOWN ? 1 : -1);
                if (sel >= 0 && sel < s->inbox.count) {
                    s->inboxSel = (uint8_t)sel;
                    am_inbox_mark_read_at(&s->inbox, s->inboxSel);
                }
                s->dirty = true;
            } else if (key == KEY_MENU && s->inbox.count) {
                if (am_compose(am_inbox_at(&s->inbox, s->inboxSel)))
                    break;
                s->screen = AM_SCR_INBOX;
                s->dirty = true;
            } else if (key == KEY_F) {   /* # compose new */
                if (am_compose(NULL)) break;
                s->screen = AM_SCR_INBOX;
                s->dirty = true;
            }
            /* digits and everything else: ignored, no freq change */
        }
        if (s->dirty) am_draw(s);
        SYSTEM_DelayMs(10);
    }
    s->inboxView = false;
    s->screen = AM_SCR_MAIN;
    am_background = wasBackground;
    am_irq_latch = 0;
    am_redraw();
}

void APP_RunAprsMsg(void)
{
    am_pending = false;
    if (am_pending_inbox) {
        am_pending_inbox = false;
        am_run_inbox();
        return;
    }
    if (am_pending_edit >= 0) {
        uint8_t id = (uint8_t)am_pending_edit;
        am_pending_edit = -1;
        am_run_editor(id);
        return;
    }
    am_enter();
}
#endif /* APRSMSG_HOST_TEST */
