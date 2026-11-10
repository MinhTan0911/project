# Teensy 4.1 AR4 bridge — compile-only, motion disabled

The sketch uses the same protocol/bridge headers as ROS tests. It does not contain
IK/FK, a motor PID, trajectory interpolation, STEP/DIR or AS5600 code. Its MKS
backend is explicitly unverified: no RS485 bytes are sent, encoders remain invalid,
ARM is rejected and `stop_confirmed` stays false. This is not runnable motor firmware.

Pins: USB `Serial`; reserved RS485 `Serial1` RX=0, TX=1, auto-direction transceiver,
no DE/RE pin. Confirm transceiver signal direction and 3.3 V compatibility before
wiring. LS J1..J6: 26,27,28,32,30,31; retain INPUT_PULLDOWN, COM→GPIO, NC→GND,
NO→3.3 V, HIGH=pressed. This wiring does not detect broken wires. E-stop 39 retains
the old INPUT_PULLUP/LOW-active setting. Polling is bounded; no physical latency
claim has been measured. Brakes and power-loss drop protection remain out of scope.

## Verify using your Arduino IDE

1. Run `python3 scripts/prepare_ar4_firmware.py` from the workspace root.
2. Add `https://www.pjrc.com/teensy/package_teensy_index.json` to Arduino IDE's
   Additional Boards Manager URLs; install Teensy (tested core 1.62.0).
3. Sketch → Include Library → Add .ZIP Library: select
   `firmware/generated/Ar4Bridge.zip`. Regenerate/reimport after shared-header edits.
4. Open `firmware/ar4_mks_bridge/ar4_mks_bridge.ino`, choose **Teensy 4.1** and
   USB Type **Serial**, then **Verify**. Do not use Upload for this software test.

The ZIP is generated from canonical headers; do not maintain separate protocol
copies in the Arduino sketchbook.

## Verify using the CLI included in Arduino IDE

The existing `/home/tan/AppImages/arduino_ide.appimage` contains Arduino CLI 1.5.1.
It was extracted under `/tmp/squashfs-root/resources/app/lib/backend/resources/`;
Teensy 1.62.0 + GCC 15.2.1 were installed into `/tmp/ar4-ide-toolchain/`, leaving
the IDE configuration and existing sketchbook unchanged. These temporary paths
may disappear after reboot.

```bash
cd /home/tan/f_project
AR4_ARDUINO_CLI=/tmp/squashfs-root/resources/app/lib/backend/resources/arduino-cli \
AR4_ARDUINO_CONFIG=/tmp/ar4-ide-toolchain/arduino-cli.yaml \
./scripts/build_ar4_firmware.sh
```

With a normal configured installation, `./scripts/build_ar4_firmware.sh` uses
`arduino-cli` on PATH; optional AR4_ARDUINO_CLI/AR4_ARDUINO_CONFIG override it.
This script only packages headers and compiles; it has no upload command.
Artifacts are in `firmware/build/ar4_mks_bridge/`. A missing Teensy udev rule
warning does not prevent compilation; this task did not install rules or access USB.

References: [PJRC serial pin table](https://www.pjrc.com/teensy/td_uart.html),
[PJRC Arduino IDE installation](https://www.pjrc.com/teensy/td_download.html).
