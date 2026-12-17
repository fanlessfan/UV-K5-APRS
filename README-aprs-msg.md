# APRS MSG for UV-K5 V1

Directed APRS messenger in resident firmware: a port of the UV-K1
APRS CFG + APRS MSG overlay apps (fanlessfan/uv-k1-aprs-msg),
integrated as a radio Mode like FM (AM/USB modes removed
2026-12-16 to fund the multi-message inbox; stored AM/USB
channel modulation maps to FM).

**Status: TX and RX proven on air (Fei confirmed 2026-12-16).**
While the screen is open the radio replicates the stock receive
state (FUNCTION_RECEIVE, AF FM, speaker amp on with REG_48 gains
zeroed for silence); diag v3 never had AF FM + amp on together,
which is why variant 3 was silent. Flash trade: audio/mic bar
compiled out (`ENABLE_AUDIO_BAR=0`, ~380 B) to fund the fix.
Flash trades for the integrated UI: audio/mic bar and RSSI bar
compiled out (`ENABLE_AUDIO_BAR=0`, `ENABLE_RSSI_BAR=0`); copy
channel to VFO (F+1) compiled out for reboot persistence
(`ENABLE_COPY_CHAN_TO_VFO=0`).

## Open / close

- **Menu -> Mode -> APRS** enters APRS mode (FM/APRS only); the
  demodulator-cycle side-key action toggles FM/APRS, and
  a side key assigned to APRS MSG enters it directly. APRS mode
  survives reboot: it is persisted in the profile pad byte (never
  written to channel EEPROM; save/load map it to FM), so CHIRP data
  is untouched and a power cycle returns to the APRS main screen,
  listening, profile intact. Changing Mode to FM in MENU
  clears the persistence. F+0 does not open APRS; in APRS mode it
  opens broadcast FM (below).
- The **main screen stays**: top = TX VFO frequency/icons as in FM,
  mode indicator reads **AP** (while receiving, the antenna/bars
  icon replaces it, as FM replaces its indicator), and the four
  lines below (pages
  3-6) show `Own>Dest`, inbox `From:text` (or the outgoing
  message) over two lines, and path + status (`DIRECT PTT`
  ready / `DIRECT wait07 1/4` / `DIRECT ACK 07` /
  `DIRECT no ack 07` / `DIRECT bcast sent`; an error note
  replaces that line).
  No signal line (removed 2026-12-16; top antenna/bars icon
  unchanged). Lines are at
  most 18 small-font chars, `~` marks a cut; a longer line would
  spill into the line below, which is what made the old
  `Own>Dest DIRECT` line leave remnants in the message line.
  RX runs as a background task; it keeps listening while MENU is
  open (TX defers until back on the main screen).
- **EXIT** on the main screen does not leave APRS. Only changing
  Mode -> FM in MENU (or the demodulator-cycle side key)
  leaves APRS and restores the RF state. Dual watch, VOX and
  power save are inhibited in APRS mode; frequency/channel keys and
  F+2 (A/B) / F+6 (power) still work and re-arm RX.
- **Broadcast FM in APRS mode**: F+0 (or a side key assigned to
  FM) opens the broadcast FM screen/audio at the last station;
  APRS RX keeps listening underneath and the audio keeps playing
  (APRS has no sound to switch to). Tuning/scan work on the
  broadcast screen as in FM mode. A **new valid message only**
  (not ACK/REJ or a duplicate copy) brings the APRS screen to the
  foreground and runs the F4HWN **SetEOT** sequence (400/400/
  500/600 Hz beeps and/or green LED blink per the SetEOT menu
  setting: 1 beep, 2 LED, 3 both, 0 silent/no blink), each tone
  briefly muting the broadcast; inbox shows, auto-ack
  transmits, then broadcast audio resumes in the
  background on the APRS screen. F+0 there returns broadcast to
  the foreground; F+0 or EXIT on the broadcast screen turns
  broadcast off to the APRS screen; EXIT on the APRS screen stays
  in APRS with broadcast playing. PTT on the broadcast screen
  exits broadcast without sending (no voice TX); PTT on the APRS
  screen sends as normal, muting broadcast for the TX burst.
  Leaving APRS mode turns broadcast off. APRS mode persistence
  across reboot is unchanged (broadcast does not auto-open).
- Listens/sends on the **TX VFO frequency and power**, forced
  FM/wide/no CTCSS-DCS/compander-off while in APRS mode (restored on
  exit). Use a simplex channel, e.g. 144.390 MHz or your direct-test
  frequency with the TH-D75.

## Use

Config is in the main **MENU**, right after Mode: **ApOwn, ApDst,
ApPath, ApLvl, ApTwst, ApNum, ApMsg**. Value items work like any
menu setting (MENU, UP/DOWN, MENU). Text items (ApOwn/ApDst/ApMsg):
MENU, MENU opens the multi-tap editor; MENU saves, EXIT cancels.
PTT on the main screen sends. Inbox holds the last 16 messages
(RAM only), newest shown on the bottom lines. **\*** opens the
**full-screen inbox** (modal: digit keys cannot change the
frequency there; on the APRS main screen digits incl. 6 stay
frequency entry as in FM): `INBOX 03/16`, From, full text;
UP = newer, DOWN = older (held repeats), EXIT/\* back.
**MENU** replies to the sender, **#** composes a new message
(dest editor, then message editor, full multi-tap keyboard;
MENU commits each stage and the final commit sends at once,
EXIT at any stage cancels and restores the original
dest/message). Only the displayed message counts as read
(scrolling marks each shown; arrival while open jumps to the
new message, stays in inbox, EOT sounds); if all 16 slots are
unread, a new numbered message gets `rejNN` (not stored, no
alert) like the K1/D75, unnumbered is ignored; otherwise the
oldest read message is overwritten. A duplicate copy is acked
again without alert or a second slot. RX/auto-ack/retry keep
running while the inbox or an editor is open.

- Own/Dest edit as one `CALL-SSID` line (key 1 types `-`; no dash or
  `-0` is SSID 0; SSID 0-15). Invalid input keeps the editor open and
  the profile untouched.
- Message is multi-tap text (STAR cycles ABC/abc/123, F erases, long
  press types the digit, UP/DOWN move the cursor), up to 54 chars.
- Path: DIRECT (default) / WIDE1-1 / WIDE1+2 / ARISS.
- Level/Twist are TX AFSK tone gain/balance; defaults 66/0 are the
  proven K1 values — leave them unless a hardware TNC misses frames.
- Defaults: path DIRECT, message `HELLO`, own SSID 7, dest SSID 0.
  Nothing transmits until Own and Message are set. **ApDst empty
  (clear it in the editor with F, MENU saves; menu shows `ALL`,
  main screen `Own>ALL`) = broadcast**: PTT/compose sends the
  message unnumbered to addressee `ALL` (`:ALL      :text`),
  single TX on the configured path, no ack wait, no retry,
  status `bcast sent`. A received `ALL` message lands in the
  inbox with the usual SetEOT alert and unread flash but is
  never auto-acked or rejected; replying to it (MENU in inbox)
  sends a directed message to its sender. `BLN` bulletins are
  not taken (they would flood the 16-slot inbox).

Sending: with ApDst set, PTT transmits once and waits for
`ackNN`/`rejNN` from Dest. No ack in 30 s retries the same frame/number, at most
**four transmissions total**, then `no ack`. PTT while waiting resends
now (within the cap). A numbered message addressed to you is shown
and auto-acked (deduped per sender+number for a minute, rate limited
to one ack per 10 s). LEDs: red solid = TX, green = RX frame reception
(capture + carrier), slow red flash = unread message.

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

SysInf menu shows author/version, battery, edition, and the git
build ID (short commit hash, `+` suffix if built from a dirty tree).

Build: `make` (APRS MSG on by default; `ENABLE_APRS_MSG=0` returns
to the exact stock size). Packed bin needs `crcmod`
(`pip install crcmod`) or any fw-pack equivalent.

Edition: Broadcast configuration -- broadcast FM on
(`ENABLE_FMRADIO=1`, F+0 in FM/AM and APRS modes),
spectrum/bandscope off, screenshot on
(`ENABLE_FEAT_F4HWN_SCREENSHOT=1`, K5Viewer screen mirror over
UART; UART on for CHIRP/k5prog/viewer).

Sizes (default build): flash text 58980 + data 16 = 58996,
packed 59014 of 61439 (web-flasher limit; 2425 free);
RAM data+bss 7532 of 16384 (screenshot frame buffers).
Flash trades for APRS + Broadcast FM + screenshot: audio/mic
bar, RSSI bar, 1750 Hz tone burst, display invert,
copy channel to VFO, RX/TX timer, VOX, AM-fix, sleep,
resume-state, small-bold font, scan ranges, and the SetNFM
narrower-bandwidth menu
(`ENABLE_FEAT_F4HWN_NARROWER=0`, traded for the four-line APRS
bottom layout; a previously stored SetNFM value
still applies, the W/N bandwidth toggle still works) compiled
out. The dead SetInv/MicBar/VOX menu entries (features already
traded, they only showed NA) are gone from the menu list.

**Ham scanner removed 2026-12-17** (Fei's cut to fund the
full-screen inbox; it freed ~4.1 KB, far more than the earlier
700-1000 B toggle estimate, because the scan branches, menus,
status/main-screen icons and BK4819 hardware-scan helpers went
with it): channel/frequency scan, scan lists (ScAdd1-3, SList,
SList1-3, ScnRev menus and the scan-list icons), CTCSS/DCS scan
and the frequency scanner are gone. Broadcast FM seek/auto-scan
is untouched (`*` / `F+*` on the broadcast screen, FM and APRS
modes). Old scan keys are inert (error beep): long `*`, `F+*`,
`F+4`/long-4, long-5, `*` in the RxCTCS/RxDCS menus. The SCAN
side-key option is gone from the side-key menus; a key already
assigned SCAN in EEPROM does broadcast FM scan on the FM screen
and nothing elsewhere. Scan settings/attributes already in
EEPROM (scan lists, resume mode, per-channel scanlist bits) are
kept as stored for CHIRP compatibility but no longer do
anything. Manual channel/frequency stepping (UP/DOWN, digits)
is unchanged.

**Flashlight restored 2026-12-17** (white LED, its own GPIO, no
conflict with the red/green APRS LEDs): assign FLASH LIGHT to a
side key in MENU (F1Shrt/F1Long/F2Shrt/F2Long; an assignment
stored before it was traded works again as-is). Each press
cycles OFF -> ON -> BLINK -> SOS -> OFF. Works in FM and APRS,
on the broadcast screen, and inside the modal inbox/editor
(short press fires on release, long at 400 ms; a MENU-long
assignment is not honoured inside the modals, where MENU is
reply/commit). Blink/SOS timing pauses during an APRS TX burst.

## Test plan vs TH-D75

1. Both radios simplex, same frequency, no tones, low power, close.
   D75: APRS on that frequency, My Callsign = Dest exactly
   (callsign + SSID), auto-reply optional.
2. K5: set ApOwn/ApDst/ApMsg in MENU, Menu -> Mode -> APRS (main
   screen, APRS indicator, bottom info), PTT. Expect red LED ~1 s,
   D75 shows the message, K5 bottom line shows `ACK NN`.
3. D75 sends a numbered message to Own: with SetEOT = 3 the K5
   runs the SetEOT sequence (400/400/500/600 Hz beeps + green LED
   blink; new message only, not ACK/retransmit copy; SetEOT = 0
   stays silent; APRS tone clipping vs FM EOT still being
   investigated), inbox shows it, red auto-ack burst, D75 stops
   retrying.
4. D75 off: K5 retries at 30 s intervals, four transmissions max,
   then `no ack`. Keys responsive throughout except the ~1 s TX;
   EXIT stays in APRS (leave via MENU Mode change).
5. Invalid profile (clear Own): PTT refuses, nothing transmits.
6. Broadcast FM: in APRS mode F+0 opens the broadcast screen and
   audio; D75 sends a new numbered message: APRS screen comes to
   the foreground, SetEOT sequence over briefly muted broadcast,
   inbox + auto-ack, broadcast audio resumes in the background. F+0
   returns broadcast to the foreground; an ACK or duplicate copy
   does not switch screens. EXIT on the broadcast screen turns
   broadcast off to the APRS screen; PTT on the broadcast screen
   does the same without sending; PTT on the APRS screen sends
   with broadcast muted for the burst, then resumed.

## Limitations

- No voice/dual-watch/VOX/power-save while in APRS mode.
- No ham scanner/channel scan/scan lists/CTCSS-DCS scan at all
  (removed 2026-12-17, above); broadcast FM scan remains.
- Inbox is 16 messages, RAM only (empty at boot).
- No AM/USB modes; no contrast menu, wide RX, squelch-sensitive
  option, or DTMF live decoder (traded for the inbox; AM/USB
  removal alone freed only ~90 B of the ~730 B it cost).
- Message text max 54 chars (K1: 67; EEPROM holes are the cap).
- Replies with non-2-digit message numbers display but are not
  auto-acked (same as K1).
- No position beacon, no digipeating, no KISS — messaging only.

Contributors: fanlessfan (owner, on-air testing), Muse (Meta AI
personal agent — design, implementation, host tests). Based on
Armel F4HWN's uv-k5-firmware-custom; RX arrangement after TA1JS.
