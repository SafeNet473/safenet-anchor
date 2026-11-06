# Argon ESP32 bridge

Runs on a Particle Argon's nRF52840 and makes its USB port a serial port to the
ESP32's UART0 (GPIO1/GPIO3), the ROM bootloader's port. The host's baud rate is
copied to the ESP32 link. The host's DTR/RTS drive ESPEN (P0.24) and ESPBOOT
(P0.16, ESP32 GPIO0) like the usual auto-reset circuit, so esptool works
unchanged:

    python -m esptool -p /dev/serial/by-id/usb-SafeNet_Argon_ESP32_bridge_*-if00 -b 921600 flash-id

Build and flash over SWD (nRF52840 DK Debug out, P20):

    cmake -GNinja -S samples/argon_esp_bridge -B build/argon-bridge -DBOARD=particle_argon
    cmake --build build/argon-bridge

Logs go to RTT. Tested 2026-11-06: a 4 MB read-flash at 921600 in 52 s, two
reads identical.
