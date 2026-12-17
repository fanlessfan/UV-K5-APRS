# Install

**UV-K5 V1 only** — no marking under battery = V1. Do not flash V2/V3/UV-K1.

1. Back up EEPROM (CHIRP download or k5prog).
2. Download `UV-K5-APRS-v1.0.packed.bin` from Releases.
3. uvtools web flasher (https://egzumer.github.io/uvtools/): radio off, hold PTT, power on (white LED = bootloader), connect cable, flash, keep connected until finished.
4. Set ApOwn/ApDst/ApMsg in MENU, Mode → APRS, PTT to send.

Recovery: same procedure with stock/Armel F4HWN packed bin. Bootloader never touched. Channels/settings/APRS profile in EEPROM survive reflash; factory reset clears profile.

Build from source: `make` (arm-none-eabi), pack with fw-pack.py (needs crcmod). Packed limit 61,439 B — never ship at/over.
