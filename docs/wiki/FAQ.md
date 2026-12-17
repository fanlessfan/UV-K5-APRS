# FAQ

**Why isn't my K5 in the TH-D75 station list?** Station list shows position beacons. UV-K5-APRS sends messages only (no beacon yet). D75 shows broadcast as `dM` / `MSG G<-CALL` (G = group message to ALL).

**K5/K1 shows REJ?** Destination inbox full of unread (K5: 16, K1: 1, D75: 95). Read messages there, resend.

**Where is the scanner / AM / USB?** Removed to fund APRS flash room. Broadcast FM scan remains (`*` / `F+*` on broadcast screen). Mode is FM/APRS.

**Green LED on, nothing received?** Fixed in v1.0: green needs FSK capture + real carrier; noise sync no longer latches it.

**Which build do I have?** MENU → SysInf, bottom line = git build ID. Quote it in bug reports.

**Flashlight?** Assign FLASH LIGHT to a side key (F1/F2 short/long); press cycles OFF→ON→BLINK→SOS→OFF.

**Does APRS survive reboot?** Yes, mode + profile persist. Inbox is RAM only, empty at boot.

**Position beacon / digipeater / auto-reply / QSY?** Not in v1.0. Room exists (~2.3 KB free); planned candidates.
