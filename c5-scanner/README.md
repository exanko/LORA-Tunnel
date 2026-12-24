# 5 GHz receiver (Seeed XIAO ESP32-C5)

The Cardputer radio covers 2.4 GHz only. This firmware turns an ESP32-C5 into a
receiver for 5 GHz access points and reports them to LORA Tunnel over the Grove
port. **Not tested on hardware yet.**

It only listens for beacons: no active scan, connection, raw transmit or
Bluetooth. It visits 25 channels for 120 ms each, about three seconds per pass,
and reports each channel at once, so a position is at most a fraction of a
second old.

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
