# OBD2-2006-Hummer

OBD-II gauges and trouble-code reader for a **2006 Hummer H3**, running on a 2.8" "Cheap Yellow Display" (ESP32-2432S028, ILI9341) and talking to a **Bluetooth Classic ELM327** adapter.

The H3 uses GM's older **SAE J1850 VPW** bus, not CAN. The ELM327 handles that and auto-detects the protocol, so the firmware works on other vehicles too.

> Only the original ESP32 has Bluetooth Classic. ESP32-S3 / C3 boards (e.g. the Freenove 4") cannot connect to a Classic ELM327. They would need a BLE or WiFi adapter.

## Screens

| Tab | What it shows |
|---|---|
| **GAUGES** | Big RPM (with bar) and MPH, then coolant °F, intake air °F, battery volts, engine load %, throttle %, fuel trims (short/long term, bank 1). Values turn amber or red when out of range. Tap the RPM/speed area to switch between day and night brightness. |
| **CODES** | **READ CODES** shows the check-engine-light status, stored codes (red) and pending codes (amber) with short descriptions. **CLEAR CODES** asks for confirmation first. Clear with the engine off and the key on. |
| **LINK** | Adapter name and address, connection status, detected protocol, ELM version, readings per second, battery volts. Buttons: Reconnect, New adapter, Touch calibration. |

The dot at the top right is green when data is arriving, amber when the adapter is connected but the truck isn't answering (key off), and red when Bluetooth is down.

## First start

1. **Touch calibration:** tap the 5 crosshairs. Hold a finger on the screen during startup to redo it later.
2. **Adapter scan:** with the ELM327 plugged in and the key ON, the CYD scans for 10 s. If exactly one device looks like an OBD adapter it is used automatically. Otherwise, tap yours in the list. The choice is remembered.
3. It pairs using PIN `1234`, or `0000` on the next try. Disconnect the adapter from your phone first: it accepts one connection at a time.
4. The first protocol search can take up to 30 s.

J1850 VPW is slow (10.4 kbit/s), so expect roughly 5–10 readings per second shared between all values. RPM and speed are polled every other request. PIDs the truck doesn't support are skipped and retried once a minute.

## Build / flash

PlatformIO, env `cyd` (`platform = espressif32@6.10.0`, Arduino-ESP32 2.0.17, `huge_app.csv` partitions):

```
pio run -e cyd -t upload
```

Prebuilt binaries are in `bin/`. On Windows, `.\flash.ps1` finds the CH340 port and flashes them with esptool.

Libraries: `bodmer/TFT_eSPI@2.5.43`, `powerbroker2/ELMDuino@3.4.1`. Trouble codes are parsed by this project rather than by ELMduino, because ELMduino's parser assumes the CAN reply layout and misreads J1850 replies.

## Power

Plug the CYD into a USB socket or 12V USB adapter in the truck. Don't wire it to the OBD port's 12V pin without a proper automotive buck converter.
