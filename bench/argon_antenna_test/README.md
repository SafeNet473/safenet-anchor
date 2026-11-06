# Argon antenna test

Scans for BLE advertisements on a Particle Argon and switches the SKY13351
between the PCB antenna and the U.FL connector every 500 ms. Every 20 s it logs
each advertiser's mean RSSI on both, and the median U.FL − PCB difference, to
RTT.

2026-11-06, with an external BT antenna on U.FL: median +3.0 to +3.3 dB for
U.FL over about 55 advertisers.
