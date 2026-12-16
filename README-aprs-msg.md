# APRS MSG for UV-K5 V1

Directed APRS messenger in resident firmware: a port of the UV-K1
APRS CFG + APRS MSG overlay apps (fanlessfan/uv-k1-aprs-msg) merged
into one modal screen, because the K5 V1 has no overlay app system.

**Status: TX and RX proven on air (Fei confirmed 2026-12-16).**
While the screen is open the radio replicates the stock receive
state (FUNCTION_RECEIVE, AF FM, speaker amp on with REG_48 gains
zeroed for silence); diag v3 never had AF FM + amp on together,
which is why variant 3 was silent. Flash trade: audio/mic bar
compiled out (`ENABLE_AUDIO_BAR=0`, ~380 B) to fund the fix.
Diag build `dist/f4hwn-aprsmsg-diag.packed.bin` (VOX + RSSI bar
off in that build only) shows RX counters on the main screen;
green LED lights on sync without debounce. **Key `*` cycles RX
variants 0-5** (counters reset each press): 0 = reference FFSK
1200/1800, 1 = FFSK 1200/2400, 2 = FSK 1.2K, 3 = reference +
REG_48 AF gain max (AFSK audible, AF-alive proof), 4 = reference
+ DTMF decoder off, 5 = reference + 4-byte sync. No variant can
transmit. Lines: `D<variant> sNN aNN wNN` / `oNN fNN r-108` /
`iXXXX pNN cNN bXXXX` (alternates `AXXXX`) = FSK syncs, FIFO
almost-fulls, FIFO words drained, frames decoded, FCS failures,
RSSI dBm, REG_02 raw OR-latch hex, poll count mod 100 (loop
alive), carrier polls (RSSI > -100 dBm) mod 100, REG_0B sync
bits / REG_6F AF amplitude max.

## Open / close

- **Menu -> Mode -> APRS** opens APRS MSG (FM/AM/USB/APRS). The
  demodulator-cycle side-key action also reaches APRS after USB.
  APRS mode is transient: it is never written to channel EEPROM
  (save maps it to FM, load maps it to FM), so CHIRP data is
  untouched and a power cycle returns to the previous mode.
  F+0 no longer opens APRS MSG.
- **EXIT** returns to the previous mode and normal voice operation.
- While open, the radio listens on the **TX VFO frequency and power**
  and nothing else runs (no dual watch, no scan). Set a simplex FM
  channel with no CTCSS/DCS and no offset first — e.g. 144.390 MHz,
  or your direct-test frequency with the TH-D75.

## Use

Rows: Own, Dest, Path, Level, Twist, Msg #, Message, SEND.
UP/DOWN move, MENU edits (value rows step forward), PTT sends from
anywhere, key 6 shows the inbox (last message received, RAM only).

- Own/Dest edit as one `CALL-SSID` line (key 1 types `-`; no dash or
  `-0` is SSID 0; SSID 0-15). Invalid input keeps the editor open and
  the profile untouched.
- Message is multi-tap text (STAR cycles ABC/abc/123, F erases, long
  press types the digit, UP/DOWN move the cursor), up to 54 chars.
- Path: DIRECT (default) / WIDE1-1 / WIDE1+2 / ARISS.
- Level/Twist are TX AFSK tone gain/balance; defaults 66/0 are the
  proven K1 values — leave them unless a hardware TNC misses frames.
- Defaults: path DIRECT, message `HELLO`, own SSID 7, dest SSID 0.
  Nothing transmits until Own, Dest and Message are all set.

Sending: PTT or SEND transmits once and waits for `ackNN`/`rejNN`
from Dest. No ack in 30 s retries the same frame/number, at most
**four transmissions total**, then `no ack`. PTT while waiting resends
now (within the cap). A numbered message addressed to you is shown
and auto-acked (deduped per sender+number for a minute, rate limited
to one ack per 10 s). LEDs: red = TX, green = RX frame reception,
nothing else.

## Modem notes

TX is true Bell 202 (1200/2200 Hz) from the BK4819 tone generator —
not the chip's FSK engine, whose 1200/1800 Hz tones hardware TNCs
such as the TH-D75 may not decode. RX uses that FSK engine as a raw
bit pipe (sync on the NRZI flag run, FIFO bits decoded in software),
the arrangement proven by the TA1JS APRS firmware on this hardware.
Whether the D75 decodes our TX and we decode its ack is exactly what
the first on-air test must prove.

Profile lives in three EEPROM holes (0x0E30, 0x0F20, 0x1BD0;
80 bytes, checksummed). No CHIRP-visible field moves; a factory
reset clears the profile back to defaults.

## Install / recovery

This replaces the whole firmware (K5 V1 has no multiboot slots).

1. Back up EEPROM first (k5prog), as upstream recommends.
2. Flash `dist/f4hwn-aprsmsg.packed.bin` with your usual UV-K5
   flasher (uvtools web flasher, k5prog, UV Studio): radio off,
   hold PTT, power on (flashlight LED on = bootloader), connect
   cable, flash, keep cable connected until it reports finished.
3. Recovery is the same procedure with a stock/Armel F4HWN packed
   bin. The bootloader is never touched by this firmware.

Build: `make` (APRS MSG on by default; `ENABLE_APRS_MSG=0` returns
to the exact stock size). Packed bin needs `crcmod`
(`pip install crcmod`) or any fw-pack equivalent.

Sizes (default build): flash text 61276 + data 20 = 61296 of 61440
(144 free); RAM data+bss 3520 of 16384. Diag build:
`make ENABLE_APRS_MSG_DIAG=1 ENABLE_VOX=0` (clean first). Stock without APRS MSG:
53824 + 20. APRS MSG itself is ~7.3 KB of flash.

## Test plan vs TH-D75

1. Both radios simplex, same frequency, no tones, low power, close.
   D75: APRS on that frequency, My Callsign = Dest exactly
   (callsign + SSID), auto-reply optional.
2. K5: set Own/Dest/Message, Menu -> Mode -> APRS, PTT. Expect red LED ~1 s, D75
   shows the message, K5 shows `ACK NN` and stops retrying.
3. D75 sends a numbered message to Own: K5 inbox shows it, green
   LED during reception, red auto-ack burst, D75 stops retrying.
4. D75 off: K5 retries at 30 s intervals, four transmissions max,
   then `no ack`. EXIT responsive throughout except the ~1 s TX.
5. Invalid profile (clear Own): PTT refuses, nothing transmits.

## Limitations

- Modal: no voice/dual-watch while APRS MSG is open.
- Inbox is one message, RAM only, empty at each entry.
- Message text max 54 chars (K1: 67; EEPROM holes are the cap).
- Replies with non-2-digit message numbers display but are not
  auto-acked (same as K1).
- No position beacon, no digipeating, no KISS — messaging only.

Contributors: fanlessfan (owner, on-air testing), Muse (Meta AI
personal agent — design, implementation, host tests). Based on
Armel F4HWN's uv-k5-firmware-custom; RX arrangement after TA1JS.
