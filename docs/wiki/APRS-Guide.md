# APRS Guide

## Enter APRS mode
MENU → Mode → APRS. Main screen stays, indicator **AP**, lines below show `Own>Dest`, latest message, path + status. APRS survives reboot. EXIT stays in APRS; leave via MENU → Mode → FM.

## Configure (MENU, after Mode)
- **ApOwn / ApDst**: `CALL-SSID` one line (key 1 = `-`, SSID 0–15). Exact callsign+SSID match makes a TH-D75 ack you.
- **ApDst empty = broadcast ALL** (clear with F in editor, MENU saves).
- **ApPath**: DIRECT (default) / WIDE1-1 / WIDE1+2 / ARISS.
- **ApLvl / ApTwst**: TX AFSK gain/balance, defaults 66/0, leave alone.
- **ApNum**: next message number. **ApMsg**: up to 54 chars multi-tap.

APRS uses the TX VFO frequency/power, simplex, no tones. Dual watch/VOX/power-save inhibited in APRS.

## Send
PTT sends. Directed: waits `ackNN`/`rejNN`, retries every 30 s, 4 transmissions max, then `no ack`. Broadcast (ApDst empty): one TX to `ALL`, no ack wait, status `bcast sent`.

## Receive & inbox
New message: SetEOT beeps/green blink, stored in 16-message inbox, auto-acked if directed+numbered. Slow red flash while unread.
`*` opens full-screen inbox (01/16 latest, 16/16 oldest). Digits safe inside. UP/DOWN scroll; only displayed message counts read. MENU = reply, `#` = compose new, EXIT/`*` = back.
All 16 unread → new numbered message gets `rejNN`, not stored (like TH-D75 full memory). Read the oldest to free a slot.
Received `ALL`: inbox + alert, never auto-ack/rej. Reply sends directed to sender. BLN bulletins not taken.

## Broadcast FM in APRS
F+0 opens broadcast FM; APRS listens underneath. `*` seek, `F+*` auto-scan. New message foregrounds APRS + SetEOT; audio resumes background. ACK/duplicate don't switch. PTT on broadcast screen exits broadcast without sending.
