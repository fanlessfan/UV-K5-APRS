/* Host tests for the APRS MSG core in app/aprsmsg.c.
 * Build: gcc -DAPRSMSG_HOST_TEST -Wall -Wextra -o /tmp/am_test \
 *          tests/aprsmsg_host_test.c && /tmp/am_test */
#include <stdio.h>
#include <assert.h>
#include "../app/aprsmsg.c"

static int checks;
#define CHECK(x) do { checks++; assert(x); } while (0)

/* Feed a frame through HDLC encode (flags, stuffing, NRZI) into the
 * decoder, as the BK4819 FSK FIFO would deliver line levels. */
static uint16_t loopback(const uint8_t *frame, uint8_t n, am_hdlc_t *h)
{
    uint8_t level = 1, ones = 0;
    uint16_t done = 0;
    for (int i = -40; i < n + 3; i++) {
        uint8_t byte = (i < 0 || i >= n) ? 0x7E : frame[i];
        bool stuff = i >= 0 && i < n;
        for (int bit = 0; bit < 8; bit++) {
            uint8_t b = (byte >> bit) & 1u;
            if (!b) level ^= 1u;
            uint16_t d = am_hdlc_bit(h, level);
            if (d) done = d;
            if (stuff) {
                if (!b) ones = 0;
                else if (++ones == 5) {
                    level ^= 1u;    /* stuffed 0 = transition */
                    d = am_hdlc_bit(h, level);
                    if (d) done = d;
                    ones = 0;
                }
            }
        }
    }
    return done;
}

int main(void)
{
    am_profile_t p;
    am_defaults(&p);
    CHECK(p.ownSsid == 7 && p.level == 66 && p.num == 1);
    CHECK(p.msgLen == 5 && memcmp(p.msg, "HELLO", 5) == 0);
    CHECK(!am_profile_sendable(&p));          /* no own yet */

    /* station parsing */
    char call[6]; uint8_t len, ssid;
    CHECK(am_parse_station("VA3EMQ-7", 8, call, &len, &ssid));
    CHECK(len == 6 && ssid == 7 && memcmp(call, "VA3EMQ", 6) == 0);
    CHECK(am_parse_station("VA3EFZ", 6, call, &len, &ssid) && ssid == 0);
    CHECK(am_parse_station("VA3EFZ-0", 8, call, &len, &ssid) && ssid == 0);
    CHECK(am_parse_station("N0CALL-15", 9, call, &len, &ssid) && ssid == 15);
    CHECK(!am_parse_station("VA3EFZ-16", 9, call, &len, &ssid));
    CHECK(!am_parse_station("-7", 2, call, &len, &ssid));
    CHECK(!am_parse_station("VA3EFZZ-7", 9, call, &len, &ssid));
    CHECK(!am_parse_station("VA3-EFZ", 7, call, &len, &ssid));
    CHECK(!am_parse_station("va3emq-7", 8, call, &len, &ssid));
    CHECK(am_parse_station("", 0, call, &len, &ssid) && len == 0);

    /* profile for frame tests: VA3EMQ-7 -> VA3EFZ-7 DIRECT */
    memcpy(p.own, "VA3EMQ", 6); p.ownLen = 6;
    memcpy(p.dst, "VA3EFZ", 6); p.dstLen = 6; p.dstSsid = 7;
    CHECK(am_profile_sendable(&p) && !am_dst_broadcast(&p));

    uint8_t frame[AM_FRAME_MAX];
    uint8_t n = am_build_frame(&p, p.dst, p.dstLen, p.dstSsid,
                               p.msg, p.msgLen, 4, frame);
    /* dest APZK5, src VA3EMQ-7 last, UI, :VA3EFZ-7 :HELLO{04 + FCS */
    CHECK(n == 7 + 7 + 2 + 1 + 9 + 1 + 5 + 3 + 2);
    CHECK(memcmp(frame + 16, ":VA3EFZ-7 :HELLO{04", 19) == 0);
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) crc = am_crc_byte(crc, frame[i]);
    CHECK(crc == 0xF0B8);

    /* paths */
    p.path = 2;
    n = am_build_frame(&p, p.dst, p.dstLen, p.dstSsid, p.msg, p.msgLen, 1, frame);
    CHECK(n == 7 + 7 + 14 + 2 + 1 + 9 + 1 + 5 + 3 + 2);
    p.path = 0;

    /* HDLC loopback + parse: message to us from VA3EFZ-7 */
    am_profile_t q;
    am_defaults(&q);
    memcpy(q.own, "VA3EFZ", 6); q.ownLen = 6; q.ownSsid = 7;
    memcpy(q.dst, "VA3EMQ", 6); q.dstLen = 6; q.dstSsid = 7;
    n = am_build_frame(&p, p.dst, p.dstLen, p.dstSsid, "HELLO", 5, 4, frame);
    am_hdlc_t h; memset(&h, 0, sizeof(h));
    uint16_t done = loopback(frame, n, &h);
    CHECK(done == n - 2);
    am_rx_t r;
    am_parse_frame(&q, h.buf, done, &r);
    CHECK(r.kind == AM_RX_MSG && r.num == 4);
    CHECK(r.srcLen == 6 && memcmp(r.src, "VA3EMQ", 6) == 0 && r.srcSsid == 7);
    CHECK(r.textLen == 5 && memcmp(r.text, "HELLO", 5) == 0);

    /* ack with Kenwood CR, addressed to VA3EMQ-7 from VA3EFZ-7 */
    n = am_build_frame(&q, q.dst, q.dstLen, q.dstSsid, "ack04\r", 6, 0, frame);
    memset(&h, 0, sizeof(h));
    done = loopback(frame, n, &h);
    CHECK(done == n - 2);
    am_parse_frame(&p, h.buf, done, &r);
    CHECK(r.kind == AM_RX_ACK && r.num == 4);

    /* rej, wrong SSID ignored, no-SSID addressee accepted, own echo ignored */
    n = am_build_frame(&q, "VA3EMQ", 6, 9, "rej04", 5, 0, frame);
    am_parse_frame(&p, frame, n - 2, &r);
    CHECK(r.kind == AM_RX_IGNORE);
    n = am_build_frame(&q, "VA3EMQ", 6, 0, "HI", 2, 0, frame);
    am_parse_frame(&p, frame, n - 2, &r);
    CHECK(r.kind == AM_RX_MSG && r.num == 0);
    n = am_build_frame(&p, p.dst, p.dstLen, p.dstSsid, "HELLO", 5, 4, frame);
    am_parse_frame(&p, frame, n - 2, &r);
    CHECK(r.kind == AM_RX_IGNORE);            /* own echo (addr is dst, not us) */

    /* corrupted frame fails FCS in loopback */
    frame[20] ^= 0xFF;
    memset(&h, 0, sizeof(h));
    CHECK(loopback(frame, n, &h) == 0);

    /* multi-tap */
    CHECK(am_multitap(2, 0, 0) == 'A');
    CHECK(am_multitap(2, 3, 0) == '2');
    CHECK(am_multitap(7, 3, 0) == 'S');
    CHECK(am_multitap(1, 0, 0) == '-');
    CHECK(am_multitap(0, 0, 0) == ' ');
    CHECK(am_multitap(2, 0, 1) == 'a');
    CHECK(am_multitap(5, 0, 2) == '5');

    /* multi-tap sequences: 2,2 cycles A->B (not digit: the hold
     * timer restarts on the cycle press, Fei 2026-12-17), 2,2,2,2
     * wraps A B C 2 A, settle after 800 ms commits, a different
     * key inserts, holding one press 400 ms gives the digit. */
    {
        am_tap_t t = {0};
        char c;
        CHECK(am_tap_press(&t, 2, 0, 0, &c) == AM_TAP_INSERT && c == 'A');
        am_tap_release(&t, 100);
        CHECK(am_tap_press(&t, 2, 0, 500, &c) == AM_TAP_CYCLE && c == 'B');
        /* held 399 ms into the second press: still B, no digit */
        CHECK(am_tap_tick(&t, true, 899, &c) == AM_TAP_NONE);
        am_tap_release(&t, 900);
        CHECK(am_tap_press(&t, 2, 0, 1000, &c) == AM_TAP_CYCLE && c == 'C');
        am_tap_release(&t, 1100);
        CHECK(am_tap_press(&t, 2, 0, 1200, &c) == AM_TAP_CYCLE && c == '2');
        am_tap_release(&t, 1300);
        CHECK(am_tap_press(&t, 2, 0, 1400, &c) == AM_TAP_CYCLE && c == 'A');
        am_tap_release(&t, 1500);
        /* settle: 800 ms after release commits, next 2 inserts */
        CHECK(am_tap_tick(&t, false, 2299, &c) == AM_TAP_NONE);
        CHECK(am_tap_tick(&t, false, 2300, &c) == AM_TAP_SETTLED);
        CHECK(am_tap_press(&t, 2, 0, 2400, &c) == AM_TAP_INSERT && c == 'A');
        am_tap_release(&t, 2500);
        /* different key inserts its first letter immediately */
        CHECK(am_tap_press(&t, 3, 0, 2600, &c) == AM_TAP_INSERT && c == 'D');
        /* holding that press 400 ms converts to the digit, once */
        CHECK(am_tap_tick(&t, true, 2999, &c) == AM_TAP_NONE);
        CHECK(am_tap_tick(&t, true, 3000, &c) == AM_TAP_LONG && c == '3');
        CHECK(am_tap_tick(&t, true, 3400, &c) == AM_TAP_NONE);
        am_tap_release(&t, 3500);
        CHECK(am_tap_press(&t, 3, 0, 3600, &c) == AM_TAP_INSERT && c == 'D');
        am_tap_release(&t, 3700);
        /* 123 mode: digit inserts, never cycles */
        CHECK(am_tap_press(&t, 2, 2, 3800, &c) == AM_TAP_INSERT && c == '2');
        am_tap_release(&t, 3900);
        CHECK(am_tap_press(&t, 2, 2, 4000, &c) == AM_TAP_INSERT && c == '2');
    }

    /* retry state machine: send at t=0, retryAt=30 s, giveUp=135 s */
    CHECK(am_retry_decision(0, 30000, 135000, 1, false) == AM_RETRY_NONE);
    CHECK(am_retry_decision(29999, 30000, 135000, 1, false) == AM_RETRY_NONE);
    CHECK(am_retry_decision(30000, 30000, 135000, 1, false) == AM_RETRY_TX);
    CHECK(am_retry_decision(60000, 60000, 135000, 2, false) == AM_RETRY_TX);
    CHECK(am_retry_decision(90000, 90000, 135000, 3, false) == AM_RETRY_TX);
    /* busy channel defers, but only up to AM_RETRY_DEFER_MS */
    CHECK(am_retry_decision(30000, 30000, 135000, 1, true) == AM_RETRY_NONE);
    CHECK(am_retry_decision(34999, 30000, 135000, 1, true) == AM_RETRY_NONE);
    CHECK(am_retry_decision(35000, 30000, 135000, 1, true) == AM_RETRY_TX);
    /* hard cap: 4 transmissions, then give up even before giveUpAt */
    CHECK(am_retry_decision(120000, 120000, 135000, 4, false) == AM_RETRY_GIVEUP);
    /* give-up time reached */
    CHECK(am_retry_decision(135000, 120000, 135000, 2, false) == AM_RETRY_GIVEUP);
    /* 32-bit ms wraparound still compares correctly */
    CHECK(am_retry_decision(1000, 0xFFFFF000u, 0x00020000u, 1, false) == AM_RETRY_TX);

    /* message-number clamp + wait-status formatting */
    CHECK(am_clamp_num(0) == 1 && am_clamp_num(100) == 1 &&
          am_clamp_num(255) == 1 && am_clamp_num(7) == 7 &&
          am_clamp_num(99) == 99);
    {
        char st[24];
        am_format_wait(st, 7, 1);
        CHECK(strcmp(st, "wait ack07 try1/4") == 0);
        am_format_wait(st, 99, 4);
        CHECK(strcmp(st, "wait ack99 try4/4") == 0);
        am_format_wait(st, 0, 9);       /* garbage clamps, never 807 */
        CHECK(strcmp(st, "wait ack01 try4/4") == 0);
        char two[4];
        *am_put2(two, 255) = 0;
        CHECK(strcmp(two, "99") == 0);
    }

    /* beep dedup hash: copy hashes same, new number/text differs */
    {
        am_rx_t a = { AM_RX_MSG, "VA3EFZ", 6, 7, "HELLO", 5, 7, false };
        am_rx_t b = a;
        CHECK(am_msg_hash(&a) == am_msg_hash(&b));
        b.num = 8;
        CHECK(am_msg_hash(&a) != am_msg_hash(&b));
        b = a; b.text[0] = 'J';
        CHECK(am_msg_hash(&a) != am_msg_hash(&b));
        b = a; b.srcSsid = 9;
        CHECK(am_msg_hash(&a) != am_msg_hash(&b));

    }

    /* inbox ring: store, newest first, dup, full+unread rej,
     * unnumbered ignore, mark-read allows overwrite oldest */
    {
        am_inbox_t box; memset(&box, 0, sizeof(box));
        am_rx_t m = { AM_RX_MSG, "VA3EFZ", 6, 7, "HELLO", 5, 7, false };
        CHECK(am_inbox_push(&box, &m) == AM_IN_STORED);
        CHECK(box.count == 1);
        CHECK(am_inbox_push(&box, &m) == AM_IN_DUP);
        CHECK(box.count == 1);
        m.num = 8; memcpy(m.text, "SECOND", 6); m.textLen = 6;
        CHECK(am_inbox_push(&box, &m) == AM_IN_STORED);
        CHECK(strcmp(am_inbox_at(&box, 0)->text, "SECOND") == 0);
        CHECK(strcmp(am_inbox_at(&box, 1)->text, "HELLO") == 0);
        /* fill remaining 14 slots, all unread */
        for (uint8_t i = 0; i < 14; i++) {
            m.num = (uint8_t)(10 + i);
            m.text[0] = (char)('A' + i); m.textLen = 1;
            CHECK(am_inbox_push(&box, &m) == AM_IN_STORED);
        }
        CHECK(box.count == AM_INBOX_N);
        m.num = 50; m.text[0] = 'Z';
        CHECK(am_inbox_push(&box, &m) == AM_IN_REJ);
        CHECK(box.count == AM_INBOX_N);
        m.num = 0;
        CHECK(am_inbox_push(&box, &m) == AM_IN_IGNORE);
        /* dup of stored still dup when full */
        m.num = 7; memcpy(m.text, "HELLO", 5); m.textLen = 5;
        CHECK(am_inbox_push(&box, &m) == AM_IN_DUP);
        /* only displayed counts read: marking newest read does
         * not defeat reject while oldest is still unread */
        am_inbox_mark_read_at(&box, 0);
        m.num = 51; m.text[0] = 'Y'; m.textLen = 1;
        CHECK(am_inbox_push(&box, &m) == AM_IN_REJ);
        /* viewing oldest marks it read: next overwrites it */
        am_inbox_mark_read_at(&box, AM_INBOX_N - 1);
        m.num = 51; m.text[0] = 'Y'; m.textLen = 1;
        CHECK(am_inbox_push(&box, &m) == AM_IN_STORED);
        CHECK(strcmp(am_inbox_at(&box, 0)->text, "Y") == 0);
        CHECK(am_inbox_at(&box, AM_INBOX_N - 1)->num == 8);
        /* wrap: many pushes keep newest-first order */
        for (uint8_t i = 0; i < 20; i++) {
            m.num = (uint8_t)(60 + i); m.text[0] = (char)('a' + i % 26);
            m.textLen = 1;
            am_inbox_mark_read_at(&box, AM_INBOX_N - 1);
            CHECK(am_inbox_push(&box, &m) == AM_IN_STORED);
        }
        CHECK(am_inbox_at(&box, 0)->num == 79);
        CHECK(am_inbox_at(&box, 15)->num == 64);
    }

    /* APRS-mode persistence pad byte: FM prev (AM/USB prev maps
     * to FM now), garbage
     * and cleared values never decode (no stuck APRS after reset) */
    {
        uint8_t prev = 99;
        CHECK(am_persist_decode(am_persist_encode(0), &prev) && prev == 0);
        CHECK(am_persist_decode(am_persist_encode(1), &prev) && prev == 0);
        CHECK(am_persist_decode(am_persist_encode(2), &prev) && prev == 0);
        CHECK(!am_persist_decode(0, &prev));
        CHECK(!am_persist_decode(0xFF, &prev));
        CHECK(!am_persist_decode(0xA3, &prev));

        /* default mode APRS: fresh/factory (no valid profile)
         * boots APRS; persisted APRS boots APRS; valid profile
         * with persist cleared = user chose FM, stays FM */
        CHECK(am_boot_into_aprs(0, false));
        CHECK(am_boot_into_aprs(0xFF, false));
        CHECK(am_boot_into_aprs(am_persist_encode(0), true));
        CHECK(!am_boot_into_aprs(0, true));
        CHECK(!am_boot_into_aprs(0xFF, true));
    }

    /* main-screen lines (pages 3-6): every builder stays within
     * the 18-char page, '~' marks a cut, nothing spills into the
     * line below */
    {
        char line[24];
        am_profile_t d;
        am_defaults(&d);
        memcpy(d.own, "VA3EMQ", 6); d.ownLen = 6; d.ownSsid = 5;
        memcpy(d.dst, "VA3EMQ", 6); d.dstLen = 6; d.dstSsid = 0;
        CHECK(strcmp(am_format_own_dst(line, &d), "VA3EMQ-5>VA3EMQ") == 0);
        d.dstSsid = 15; d.ownSsid = 15;   /* worst case: 19 chars */
        CHECK(strcmp(am_format_own_dst(line, &d),
                     "VA3EMQ-15>VA3EMQ-~") == 0);
        CHECK(strlen(line) == 18);
        am_defaults(&d);
        CHECK(strcmp(am_format_own_dst(line, &d), "set ApOwn>ALL") == 0);

        /* message over two lines, exact fit and cut */
        char l2[24];
        am_format_msg_lines(line, l2, "", 0, 0, "", 0, "HELLO", 5);
        CHECK(strcmp(line, "HELLO") == 0 && l2[0] == 0);
        am_format_msg_lines(line, l2, "", 0, 0, "", 0,
                            "123456789012345678", 18);
        CHECK(strcmp(line, "123456789012345678") == 0 && l2[0] == 0);
        am_format_msg_lines(line, l2, "", 0, 0, "", 0,
                            "123456789012345678901234567890123456", 36);
        CHECK(strcmp(line, "123456789012345678") == 0);
        CHECK(strcmp(l2, "901234567890123456") == 0);
        am_format_msg_lines(line, l2, "", 0, 0, "", 0,
                            "1234567890123456789012345678901234567", 37);
        CHECK(strcmp(l2, "90123456789012345~") == 0);
        /* inbox From:text wraps onto line 2 */
        am_format_msg_lines(line, l2, "VA3EFZ", 6, 7,
                            "HELLO", 5, "HELLO", 5);
        CHECK(strcmp(line, "VA3EFZ-7:HELLO") == 0 && l2[0] == 0);
        am_format_msg_lines(line, l2, "VA3EFZ", 6, 7,
                            "12345678901234567890", 20, "HELLO", 5);
        CHECK(strcmp(line, "VA3EFZ-7:123456789") == 0);
        CHECK(strcmp(l2, "01234567890") == 0);
        am_format_msg_lines(line, l2, "ABCDEF", 6, 15,
                            "123456789012345678901234567", 27,
                            "HELLO", 5);
        CHECK(strcmp(line, "ABCDEF-15:12345678") == 0);
        CHECK(strcmp(l2, "90123456789012345~") == 0);

        /* path + status, all paths/states fit */
        CHECK(strcmp(am_format_path_status(line, 0, AM_ACK_NONE, 0, 0),
                     "DIRECT PTT") == 0);
        CHECK(strcmp(am_format_path_status(line, 0, AM_ACK_WAIT, 7, 1),
                     "DIRECT wait07 1/4") == 0);
        CHECK(strcmp(am_format_path_status(line, 1, AM_ACK_WAIT, 99, 4),
                     "WIDE1-1 wait99 4/4") == 0);
        CHECK(strlen(line) == 18);
        CHECK(strcmp(am_format_path_status(line, 2, AM_ACK_OK, 7, 1),
                     "WIDE1+2 ACK 07") == 0);
        CHECK(strcmp(am_format_path_status(line, 3, AM_ACK_REJ, 7, 1),
                     "ARISS REJ 07") == 0);
        CHECK(strcmp(am_format_path_status(line, 0, AM_ACK_GAVEUP, 7, 4),
                     "DIRECT no ack 07") == 0);
        CHECK(strcmp(am_format_path_status(line, 0, AM_ACK_WAIT, 0, 9),
                     "DIRECT wait01 4/4") == 0);
        CHECK(strcmp(am_format_path_status(line, 0, AM_ACK_BCAST, 0, 1),
                     "DIRECT bcast sent") == 0);
        CHECK(strcmp(am_format_path_status(line, 2, AM_ACK_BCAST, 0, 1),
                     "WIDE1+2 bcast sent") == 0);
        CHECK(strlen(line) == 18);

    }

    /* Modal key edge: entry key still down is not a fresh press
     * (767d59b * opened then instantly closed the inbox); release
     * then press again is. Keys: STAR=14-ish, INVALID=last; use
     * arbitrary distinct codes, helper is code-agnostic. */
    CHECK(!am_key_press_edge(14, 14, 99));   /* opening * held */
    CHECK(!am_key_press_edge(14, 99, 99));   /* released */
    CHECK(am_key_press_edge(99, 14, 99));    /* * pressed again */
    CHECK(am_key_press_edge(99, 10, 99));    /* other key */
    CHECK(!am_key_press_edge(10, 10, 99));   /* held repeat no edge */

    /* modal side-key flashlight trigger (flashAct=1) */
    CHECK(am_side_flash_trigger(1, 0, 1, 100, true, false));   /* short=flash, released */
    CHECK(!am_side_flash_trigger(1, 0, 1, 100, false, false)); /* still held, no fire yet */
    CHECK(!am_side_flash_trigger(3, 0, 1, 100, true, false));  /* short=other action */
    CHECK(am_side_flash_trigger(3, 1, 1, 400, false, false));  /* long=flash at 400 ms */
    CHECK(!am_side_flash_trigger(3, 1, 1, 399, false, false)); /* not long yet */
    CHECK(!am_side_flash_trigger(1, 3, 1, 500, true, true));   /* long fired: no short on release */
    CHECK(!am_side_flash_trigger(1, 3, 1, 500, false, false)); /* held past long, long=other */

    /* Red LED: TX solid overrides all; green RX overrides the
     * unread flash; unread flashes 200 ms per 2 s; read = off. */
    CHECK(am_led_red(true, false, false, 1000));    /* TX solid */
    CHECK(am_led_red(true, true, true, 1000));      /* TX > green */
    CHECK(!am_led_red(false, true, true, 0));       /* green > flash */
    CHECK(am_led_red(false, false, true, 0));       /* flash on */
    CHECK(am_led_red(false, false, true, 199));
    CHECK(!am_led_red(false, false, true, 200));    /* flash off */
    CHECK(!am_led_red(false, false, true, 1999));
    CHECK(am_led_red(false, false, true, 2000));    /* next period */
    CHECK(!am_led_red(false, false, false, 0));     /* all read */

    /* Green LED: carrier-qualified RX hold or EOT blink phase
     * only. Phase: EOT step writes counter&1 for counter 0..8
     * then increments, so on = counter 2,4,6,8; 0/9 off;
     * SetEOT 0/1 never blinks; blink state must be 2. */
    CHECK(!am_led_green(false, false));
    CHECK(am_led_green(true, false));
    CHECK(am_led_green(false, true));
    CHECK(!am_eot_green_phase(3, 2, 0));
    CHECK(!am_eot_green_phase(3, 2, 1));
    CHECK(am_eot_green_phase(3, 2, 2));
    CHECK(!am_eot_green_phase(3, 2, 3));
    CHECK(am_eot_green_phase(2, 2, 8));
    CHECK(!am_eot_green_phase(3, 2, 9));
    CHECK(!am_eot_green_phase(1, 2, 2));   /* beep only */
    CHECK(!am_eot_green_phase(0, 2, 2));   /* off */
    CHECK(!am_eot_green_phase(3, 1, 2));   /* still receiving */
    CHECK(!am_eot_green_phase(3, 0, 2));
    {
        am_inbox_t b2; memset(&b2, 0, sizeof(b2));
        CHECK(!am_inbox_any_unread(&b2));
        b2.count = 2; b2.head = 2;
        b2.m[0].unread = 0; b2.m[1].unread = 1;
        CHECK(am_inbox_any_unread(&b2));
        am_inbox_mark_read_at(&b2, 0);
        CHECK(!am_inbox_any_unread(&b2));
    }

    /* Broadcast: ApDst empty = send unnumbered to ALL, single TX,
     * no ack wait; received ALL goes to inbox, never ack/rej.
     * Empty Own still never transmits. */
    {
        am_profile_t b;
        am_defaults(&b);
        memcpy(b.own, "VA3EMQ", 6); b.ownLen = 6; b.ownSsid = 5;
        CHECK(am_dst_broadcast(&b));
        CHECK(am_profile_sendable(&b));       /* own+msg, no dst */
        b.ownLen = 0;
        CHECK(!am_profile_sendable(&b));      /* no own: no TX */
        b.ownLen = 6;
        b.msgLen = 0;
        CHECK(!am_profile_sendable(&b));      /* no message: no TX */
        b.msgLen = 5;
        memcpy(b.dst, "VA3EFZ", 6); b.dstLen = 6;
        CHECK(!am_dst_broadcast(&b));
        CHECK(am_profile_sendable(&b));
        b.dstLen = 0; b.dstSsid = 0;

        /* exact broadcast frame info: :ALL      :HELLO, no {NN */
        uint8_t bf[AM_FRAME_MAX];
        uint8_t bn = am_build_frame(&b, "ALL", 3, 0, b.msg, b.msgLen,
                                    0, bf);
        CHECK(bn == 7 + 7 + 2 + 1 + 9 + 1 + 5 + 2);
        CHECK(memcmp(bf + 16, ":ALL      :HELLO", 16) == 0);
        /* path still applies to broadcast */
        b.path = 1;
        bn = am_build_frame(&b, "ALL", 3, 0, b.msg, b.msgLen, 0, bf);
        CHECK(bn == 7 + 7 + 7 + 2 + 1 + 9 + 1 + 5 + 2);
        b.path = 0;

        /* another station broadcasts: we receive it as bcast msg */
        am_profile_t s2;
        am_defaults(&s2);
        memcpy(s2.own, "VA3EFZ", 6); s2.ownLen = 6; s2.ownSsid = 7;
        bn = am_build_frame(&s2, "ALL", 3, 0, "CQ CQ", 5, 0, bf);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_MSG && r.bcast && r.num == 0);
        CHECK(r.textLen == 5 && memcmp(r.text, "CQ CQ", 5) == 0);
        /* numbered broadcast: still a message, bcast flag set
         * (am_on_rx never acks/rejs it) */
        bn = am_build_frame(&s2, "ALL", 3, 0, "HI", 2, 9, bf);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_MSG && r.bcast && r.num == 9);
        /* "ackNN" text to ALL is a message, not an ack */
        bn = am_build_frame(&s2, "ALL", 3, 0, "ack09", 5, 0, bf);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_MSG && r.bcast);
        /* ALL-0 accepted, ALLY / ALL-1 / BLN1 not broadcast */
        bn = am_build_frame(&s2, "ALL", 3, 0, "HI", 2, 0, bf);
        memcpy(bf + 17, "ALL-0    ", 9);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_MSG && r.bcast);
        memcpy(bf + 17, "ALLY     ", 9);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_IGNORE);
        memcpy(bf + 17, "ALL-1    ", 9);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_IGNORE);
        memcpy(bf + 17, "BLN1     ", 9);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_IGNORE);
        /* own broadcast heard back: ignored */
        bn = am_build_frame(&b, "ALL", 3, 0, "HELLO", 5, 0, bf);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_IGNORE);
        /* directed message: bcast flag clear */
        bn = am_build_frame(&s2, "VA3EMQ", 6, 5, "HI", 2, 3, bf);
        am_parse_frame(&b, bf, bn - 2, &r);
        CHECK(r.kind == AM_RX_MSG && !r.bcast && r.num == 3);
        /* own>ALL on the main screen */
        char line[24];
        CHECK(strcmp(am_format_own_dst(line, &b), "VA3EMQ-5>ALL") == 0);
    }

    printf("aprsmsg host tests: %d checks passed\n", checks);
    return 0;
}
