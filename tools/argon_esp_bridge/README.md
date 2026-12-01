# Argon ESP32 bridge

Runs on a Particle Argon's nRF52840 and makes its USB port a serial port to the
ESP32's UART0 (GPIO1/GPIO3), the ROM bootloader's port. The host's baud rate is
copied to the ESP32 link. The host's DTR/RTS drive ESPEN (P0.24) and ESPBOOT
(P0.16, ESP32 GPIO0) like the usual auto-reset circuit, so esptool works
unchanged:

    python -m esptool -p /dev/serial/by-id/usb-SafeNet_Argon_ESP32_bridge_*-if00 -b 921600 flash-id

Build for the Adafruit UF2 bootloader (the Argon anchors' layout, app at
0x26000), then double-tap RESET and copy build/argon-bridge/zephyr/zephyr.uf2
to the ARGONBOOT drive:

    cmake -GNinja -S samples/argon_esp_bridge -B build/argon-bridge -DBOARD=particle_argon
    cmake --build build/argon-bridge

An Argon without that bootloader needs it first, over SWD (nRF52840 DK Debug
out, P20): particle_argon_bootloader-<ver>_s140_6.1.1.hex from
github.com/adafruit/Adafruit_nRF52_Bootloader releases.

Logs go to RTT. Tested 2026-11-06: a 4 MB read-flash at 921600 in 52 s, two
reads identical.
