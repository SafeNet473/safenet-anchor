# BT40NE anchor: calls to this computer, and what its FEM is worth

Fanstel BT40NE (nRF5340 + nRF21540) on an EVM-BT40-V1 running the anchor firmware, wired
straight to a laptop. `bt40_call.py` stands in for the ESP32, mesh, root and Pi.

    nrf/bt40ne/build.sh                  # build/bt40ne: flash ipc_radio (net core) and nrf (app core) over SWD
    python3 bench/bt40_call/bt40_call.py                 # wait for SOS / a fall
    python3 bench/bt40_call/bt40_call.py --call 92 --mute --sweep 20 --phys 1,2 --dwell 15 --csv spot1.csv

- `--sweep` compares settings at one spot: `--phys 1,2` (a new call per PHY), `--ants 0,1` and
  powers (inside a call). Each step ends as ok / reconnected / call lost / no call; the CSV is
  rewritten after every step. The line above takes 3 to 4 minutes. `--phy 1|2` for a plain call.
- One cable: J17 (UART + power). SW6 switch 2 (CTS) OFF: that line is the FEM's TX_EN. SW7 on, SW8 off.
- Logs: RTT on the app core. Needs `safenet-rpi` next to this repo and a `liblc3.so` (`--lc3`).
- Erasing a core clears UICR: write APPROTECT (and SECUREAPPROTECT) back to 0x50FA50FA before a
  reset, or the chip locks.

- Loud static = this computer's mic. Its rumble came out of the wearable's speaker and back through
  the wearable's mic (2026-12-21: -9 dBFS, now -50). The script high-passes the mic at 150 Hz and
  takes 15 dB off (`--mic-gain`); `--mute` sends silence, to tell which side a noise comes from.

## Power
20 dBm at the antenna is Fanstel's FCC setting (SoC 0 dBm + 20 dB); the firmware won't go above it.
+3 dBm is what a bare nRF5340 reaches, +8 dBm what the Argon anchors used. The nRF21540 has no
bypass, so "FEM off" can't be tested on this board, and the receive gain (LNA) can't be switched out.

## Results
2026-12-21, on the desk, laptop RSSI of the anchor's advertising (median):

| ANT_SEL | +3 dBm | +8 dBm | +20 dBm |
|---|---|---|---|
| 0 | -44 | -37 | -24 |
| 1 | -42 | -36 | -18 |

Which ANT_SEL level is the u.FL is not known yet. Same day, call with wearable 92 on the desk (one
5 s step each): under 0.5 % lost both ways at every power, SDUs resent 32 / 18 / 10 % at
+3 / +8 / +20 dBm. Too close and too short to compare: do it at range.

LE 1M against 2M, same day, on the desk at +20 dBm (three 15 s steps each): both 3/3 held, under
0.1 % lost, 4 % and 3 % resent. 1M first dropped calls and crashed the wearable; that took the
wearable's `crash-record` branch (no scan or flash writes during a call, and
`CONFIG_BT_CONN_TX_NOTIFY_WQ`, also set here). An older wearable image will still do it.

## Open
Twice the anchor stopped sending on the UART and started again when the debugger connected. The
second time the chip had just booted from a pin reset with its RAM contents gone, so it had been
off or held in reset, not crashed. Cause unknown; the DK was attached both times. Next step: run
with the debug cable unplugged.
