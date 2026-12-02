# safenet-anchor

Firmware for a SafeNet **anchor**: an nRF52840 that listens for wearables and
carries their calls, wired over UART to an ESP32 that joins the Wi-Fi mesh to
the root. The bench anchors are Particle Argons (both chips on one board) and
Pro Micro + ESP32 DevKit pairs.

| Path | What |
|---|---|
| `nrf/` | Zephyr app for the anchor's nRF52840: scans wearable adverts and reports RSSI sightings, connects for voice calls (`sn_voice`), frames everything to the ESP (`sn_esp_link`) |
| `esp/` | ESP-IDF image for the anchor's ESP32: nRF UART ↔ mesh, voice batching (`sn_voice_relay`). Mesh core from `common/esp/sn_esp_core` |
| `tools/argon_esp_bridge/` | nRF app that turns an Argon's nRF into a USB bridge to its ESP32, to flash the ESP with esptool |
| `tools/argon_esp_watch.sh` | Flashes every bench Argon's ESP32 and nRF in one go, through the bridge |
| `bench/argon_antenna_test/` | Argon antenna switch (chip vs U.FL) bring-up |
| `bench/uart_tester/`, `bench/nrf_uart_echo/` | UART link bring-up between the two chips (ESP32 side, nRF side) |
| `tests/` | Host tests (`tests/run.sh`) |
| `common/` | safenet-common (submodule): protocol, provisioning, shared nRF and ESP code |

## Get it

```sh
git clone --recurse-submodules git@github.com:SafeNet473/safenet-anchor.git
```

## Build

nRF Connect SDK 3.4.1 (`source ~/.voice-build/ncsenv.sh` style toolchain env),
ESP-IDF 6.1. Build directories under `build/` are what `argon_esp_watch.sh`
looks for.

```sh
# nRF: Argon or Pro Micro. Bench builds keep the other team's wearables out.
west build -b particle_argon -d build/argon3 nrf -- -DCONFIG_SN_COMPANY_ID=0xFFFE -DCONFIG_SN_ANCHOR_ID=3
west build -b promicro_nrf52840/nrf52840/uf2 -d build/apm nrf -- -DCONFIG_SN_COMPANY_ID=0xFFFE

# ESP32 on a DevKit, and on an Argon (console off, link on the UART0 pins)
cd esp
idf.py -B ../build/esp -D SDKCONFIG=../build/esp/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;<bench defaults>" build
idf.py -B ../build/esp-argon -D SDKCONFIG=../build/esp-argon/sdkconfig \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;<bench defaults>;argon.defaults" build

# The Argon USB bridge
west build -b particle_argon -d build/argon-bridge tools/argon_esp_bridge
```

The ESP image is always an anchor. The root is its own image in safenet-root,
so `CONFIG_SN_ROOT_MAC` is gone. The mesh settings (`CONFIG_SN_MESH_*`) must
match the root's build.

## Provisioning

A provisioned nRF uses the company and anchor ID the Pi's setup tool wrote to
its flash (`SN SET company=<c> id=<n>` on its USB console). Its ESP32 copies the
company ID from the nRF's status frame and restarts once, so an Argon's ESP32
needs no USB. Unprovisioned boards use the build's `CONFIG_SN_COMPANY_ID` and
`CONFIG_SN_ANCHOR_ID`.

The host reaches the ESP32 through the nRF's console: `SN ESP?` answers with
the ESP32's own `SN-PROV ... kind=esp32 ... mesh=<layer>` line (0 = not on a
mesh), and `SN ESP SET|ERASE` run there. `SN ERASE` on the nRF erases both.
Lines travel as `SN_T_PROV` frames on their UART. An ESP32 erased on its own
takes the company back from the nRF within seconds.

Updating firmware needs no buttons either: `SN BOOT` puts the nRF in its UF2
bootloader; for the ESP32, copy the bridge (`tools/argon_esp_bridge`), run
esptool, then open the bridge at 1200 baud to get back to the bootloader for
the anchor .uf2.

## Tests

```sh
tests/run.sh
```

## Related repos

safenet-common (protocol, at `common/`), safenet-root, safenet-wearable,
safenet-rpi.
