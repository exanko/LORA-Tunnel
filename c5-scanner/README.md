# 5 GHz receiver (Seeed XIAO ESP32-C5)

The Cardputer radio covers 2.4 GHz only. This firmware turns an ESP32-C5 into a
receiver for 5 GHz access points and reports them to LORA Tunnel over the Grove
port. Version 1.0.0 worked on hardware on 2026-12-31 (43 minutes, no link errors,
5.05 s per pass). Version
1.1.0 ran for 204 minutes the same day: 3.59 s per pass, no failed channels and
no link errors. Not tested on the move yet.

It only listens for beacons: no active scan, connection, raw transmit or
Bluetooth. It stays 120 ms on each of 25 channels, a little longer than the usual
beacon interval, and reports each channel at once, so a position is at most a
fraction of a second old.

Version 1.1.0 receives continuously instead of requesting a scan per channel,
which cost about 80 ms extra each time. After every third channel it adds a visit
to a channel where access points were heard recently. Expected: 3.1 to 4.2 s per
pass, busy channels about every 2 to 3 s when there are few of them. If continuous
reception hears nothing, it tries ordinary passive scans and keeps them if they
do. `info` on the USB port shows the method in use and the last pass time.

| Grove (Cardputer) | XIAO ESP32-C5 |
|---|---|
| black, GND | GND |
| red, 5 V | 5V |
| yellow, G2 | D7 / GPIO12 |
| white, G1 | D6 / GPIO11 |

Use a 5 GHz-capable antenna. Unplug Grove before connecting USB to the XIAO.

## Install and try without the Cardputer

1. Flash `...XIAO-ESP32C5-FACTORY-0x0.bin` from the workflow artifact at address
   `0x0`, for example with <https://espressif.github.io/esptool-js/>.
2. Open its USB serial port at 115200 baud and type `scan`. Networks appear as
   lines starting with `A`, a pass ends with `E`. `stop` ends it.

## Use with LORA Tunnel

Settings > Capture modes, turn **Drive / Wi-Fi 5 GHz** on. The page reports
whether the receiver answers. Capture works without it; the page then shows a
warning. The link is described in [`include/c5_link.h`](../include/c5_link.h).
