# UV-K5-APRS — UV-K5 APRS

**Version 1.0** · APRS messaging firmware for the **Quansheng UV-K5 V1**

UV-K5-APRS turns a UV-K5 V1 into a real APRS messenger. APRS is a
first-class radio **Mode** (FM / APRS), fully integrated into the
radio — not an add-on screen. Send and receive directed APRS
messages with acknowledgements, read them in a full-screen inbox,
reply or compose on the keypad, broadcast to everyone, and keep
listening to broadcast FM underneath while APRS watches for
messages.

Based on [Armel F4HWN's uv-k5-firmware-custom](https://github.com/armel/uv-k5-firmware-custom)
(Broadcast edition configuration; upstream README kept as
[README-upstream.md](README-upstream.md)). Developed and on-air
tested with **Muse** (Meta AI
personal agent — design, implementation, host tests).

> ⚠️ **UV-K5 V1 only.** Check the label under the battery: no
> marking = V1. **Do not flash on UV-K5 V2, UV-K5 V3, or UV-K1** —
> mismatched firmware can leave the radio unable to boot. This
> firmware replaces the whole radio firmware (the K5 V1 has no
> multiboot slots); the bootloader is never touched, so recovery
> is always possible by reflashing stock/F4HWN firmware.

## APRS features

- **APRS Mode** — MENU → Mode → APRS. The normal main screen
  stays (frequency, icons), mode indicator reads **AP**, and the
  lines below show `Own>Dest`, the latest message, and
  path + status. APRS mode **survives reboot**. EXIT does not
  leave APRS; leave via MENU → Mode → FM. Digit keys still
  change frequency exactly as in FM.
- **Directed messaging** — PTT sends to ApDst and waits for
  `ackNN` / `rejNN`. No ack in 30 s retries the same frame,
  **four transmissions max**, then `no ack`. Status line shows
  `wait07 1/4`, `ACK 07`, `REJ 07`, `no ack 07`.
- **Auto-ack** — a numbered message addressed to you is stored
  and auto-acked (deduplicated, rate-limited, deferred while the
  channel is busy). Kenwood trailing-CR acks (`ack04\r`) handled.
- **16-message inbox, full screen** — `*` opens it (`01/16` =
  latest, `16/16` = oldest). Inside, the full keyboard is safe:
  digits cannot change frequency. UP/DOWN scroll (held repeats);
  only the displayed message counts as read. Inbox is RAM only
  (empty at boot). If all 16 are unread, a new numbered message
  gets **`rejNN`** — not stored, no alert — exactly like a
  TH-D75 with a full message memory.
- **Reply & compose** — in the inbox, **MENU** replies to the
  sender, **`#`** composes a new message (dest editor → message
  editor, full multi-tap ABC/abc/123, hold for digit). Final
  MENU sends immediately; EXIT cancels and restores the original
  dest/message. RX, auto-ack and retry keep running inside the
  inbox and editors.
- **Broadcast messages** — clear ApDst (menu shows `ALL`, screen
  `Own>ALL`) and PTT sends an unnumbered message to addressee
  `ALL`: single TX, no ack wait, no retry, status `bcast sent`.
  Received `ALL` messages land in the inbox with the usual alert
  but are never auto-acked or rejected. Replying to one sends a
  directed message to its sender. (`BLN` bulletins are not
  taken — they would flood the 16-slot inbox.)
- **SetEOT alert** — a new valid message runs the stock F4HWN
  end-of-transmission sequence (400/400/500/600 Hz beeps and/or
  green LED blink per the SetEOT menu setting), in the inbox and
  editors too. Never on ACK/REJ/duplicate.
- **LEDs** — red solid = TX, green = receiving a frame (real
  carrier required), **slow red flash = unread message waiting**
  (stops when all read). White LED = flashlight (below).
- **Broadcast FM inside APRS** — F+0 opens broadcast FM
  (seek `*`, auto-scan `F+*`) while APRS keeps listening
  underneath. A new message brings the APRS screen forward with
  the SetEOT alert; broadcast audio resumes in the background.
  ACKs and duplicates don't switch screens.
- **Paths** — DIRECT (default), WIDE1-1, WIDE1-1+WIDE2-1, ARISS.
- **Modem** — TX is true Bell 202 (1200/2200 Hz) from the BK4819
  tone generator, decodable by hardware TNCs such as the
  TH-D75. RX uses the BK4819 FSK engine as a raw bit pipe with
  software NRZI/HDLC/FCS (the arrangement proven by the TA1JS
  APRS firmware on this hardware).
- **Profile in EEPROM** — Own/Dest/path/level/twist/number/
  message survive reflashing; no CHIRP-visible field moves.
  Invalid Own/message never transmits.

## Also in this build

- FM voice as in F4HWN Broadcast edition, big frequency display,
  K5Viewer screenshot mirror over UART, CHIRP/k5prog support.
- **Flashlight** — **F1Long by default** on a fresh/factory
  radio (existing side-key assignments are kept on upgrade);
  assignable to any side key (F1Shrt/F1Long/F2Shrt/F2Long).
  Each press cycles OFF → ON → BLINK → SOS → OFF, in FM, APRS,
  broadcast and inbox.
- **Default mode APRS** — a fresh/factory radio boots into APRS
  mode. Choosing FM in MENU sticks across reboots.
- **Welcome / SysInf** — K5-APRS v1.0 design with aprs.world-style
  antenna icon on the welcome screen; SysInf shows K5-APRS,
  v1.0 and the git **build ID** (short commit hash) — quote it
  in bug reports.

## Traded away for APRS room

The K5 V1 flash limit is 61,439 bytes; APRS had to be funded.
Removed: **ham scanner** (channel/frequency scan, scan lists,
CTCSS/DCS scan — broadcast FM scan remains), **AM/USB modes**
(Mode is FM/APRS; stored AM/USB channels map to FM), spectrum/
bandscope, VOX, sleep, audio/RSSI bars, 1750 Hz tone, display
invert, copy-channel-to-VFO, contrast menu, wide RX, DTMF live
decoder, and a few smaller items. Old scan keys are inert
(error beep). Details in
[README-aprs-msg.md](README-aprs-msg.md).

Not included (yet): position beacon, digipeating, KISS TNC,
auto-reply, QSY. Messaging only — a message-only station will
not appear in a TH-D75 station list (that lists position
beacons); the D75 shows group messages as `MSG G<-CALL`.

## Install

1. **Back up your EEPROM first** (CHIRP download or k5prog).
2. Download `UV-K5-APRS-v1.0.packed.bin` from
   [Releases](https://github.com/fanlessfan/UV-K5-APRS/releases).
3. Flash with the [uvtools web flasher](https://egzumer.github.io/uvtools/)
   (or k5prog / UV Studio): radio off, **hold PTT, power on**
   (white LED on = bootloader), connect cable, flash, keep the
   cable connected until it reports finished.
4. Recovery: same procedure with a stock or Armel F4HWN packed
   bin. Your channels/settings/profile in EEPROM survive.

## Configure

MENU, right after Mode: **ApOwn, ApDst, ApPath, ApLvl, ApTwst,
ApNum, ApMsg**.

- ApOwn/ApDst: one `CALL-SSID` line each (key 1 types `-`;
  no dash or `-0` = SSID 0; SSID 0–15). Exact callsign+SSID
  match is what makes a TH-D75 ack you. ApDst empty = broadcast
  to ALL.
- ApMsg: up to 54 chars, multi-tap (`*` cycles ABC/abc/123,
  F erases, hold = digit).
- ApPath: DIRECT default. ApLvl/ApTwst: TX AFSK gain/balance,
  defaults 66/0 — leave them unless a hardware TNC misses frames.
- APRS listens/sends on the **TX VFO frequency and power**,
  forced FM/wide/no tones/compander-off in APRS mode. Use a
  simplex frequency (e.g. 144.390 MHz, or a direct-test
  frequency with your other radio). Dual watch, VOX and power
  save are inhibited in APRS mode.

## Keys (APRS mode)

| Key | Action |
|---|---|
| PTT | Send message (or broadcast if ApDst empty) |
| `*` | Full-screen inbox |
| MENU (in inbox) | Reply to sender |
| `#` (in inbox) | Compose new message |
| UP/DOWN (in inbox) | Newer / older message |
| EXIT / `*` (in inbox) | Back to APRS screen |
| F+0 | Broadcast FM foreground/background |
| Digits | Frequency entry, as in FM |
| F+2 / F+6 | A/B VFO / power, as in FM |

Full guide: see the [Wiki](https://github.com/fanlessfan/UV-K5-APRS/wiki).

## On-air tested

Two-way messaging with acks both ways against a Kenwood TH-D75
and a UV-K1 running APRS MSG, including broadcast-to-ALL
(D75 shows `dM` / `MSG G<-CALL`), inbox-full `rejNN`,
unread flash, broadcast-FM-in-APRS alerting, and flashlight.
212 host tests pass.

## Build

`make` with an arm-none-eabi toolchain (APRS on by default;
`ENABLE_APRS_MSG=0` returns toward stock). Packed bin needs
`crcmod` (`pip install crcmod`) or any fw-pack equivalent.
Never ship a packed bin at/over 61,439 bytes.

## Credits & license

- Base firmware: **Armel F4HWN**,
  [uv-k5-firmware-custom](https://github.com/armel/uv-k5-firmware-custom)
- RX arrangement after **TA1JS** APRS firmware
- APRS design, implementation, host tests: **Muse** (Meta AI
  personal agent), directed and on-air tested by **fanlessfan**
- Sister project: [uv-k1-aprs-msg](https://github.com/fanlessfan/uv-k1-aprs-msg)
  (APRS messaging apps for UV-K1)

Apache License 2.0, as upstream — see [LICENSE](LICENSE).
Amateur radio use only; you are responsible for your transmissions.
