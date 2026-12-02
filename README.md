# CYD ThermoMaven Display

A desk display for a [ThermoMaven](https://www.thermomaven.com/) G1 meat thermometer on a
~$15 ESP32 "Cheap Yellow Display" (CYD) board: current probe temperature, target
temperature and cooking state, with a tap on the target to change it.

This build talks to **Home Assistant** (via the fixed
[ThermoMaven-ha](https://github.com/djiesr/ThermoMaven-ha) integration) over its local
REST API. A standalone build that talks to the ThermoMaven cloud directly, with no Home
Assistant required, is planned next.

## Setup

1. Flash it (see below).
2. On first boot it joins a saved WiFi network, or shows the on-screen network picker if
   none is saved.
3. Open **http://thermomaven.local** (or the board's IP, shown on the web page once
   connected) and fill in:
   - Home Assistant base URL (e.g. `http://homeassistant.local:8123`)
   - A [long-lived access token](https://www.home-assistant.io/docs/authentication/#long-lived-access-token)
     from your Home Assistant profile page
   - The climate entity id for the probe (e.g.
     `climate.kitchen_thermomaven_g1_rmna_probe_1_control`)
   - Optionally, the cooking-state sensor entity id, to show COOKING / RESTING / DONE
4. Tap the target temperature box on the display to bring up a number pad and set a new
   target.

## Settings page

`http://thermomaven.local` also has:
- **Rotate screen 180 degrees** and **Invert colours**, for whichever way the board ends
  up mounted / wired.
- **Recalibrate touch**, if taps land in the wrong place.
- **Firmware update (OTA)** at `/update` -- upload a new `.bin` without a USB cable.

## Build

Needs [PlatformIO](https://platformio.org/).

```
pio run -e cyd -t upload     # over USB
```

A board already running one of this user's other CYD firmwares (CYD-OBD2,
CYD-PhotoFrame) can take this firmware from its own `/update` page instead -- it shares
the same OTA partition layout, so WiFi and touch calibration carry over without a USB
reflash.

## Pins / board

Standard 2.8" CYD (ESP32-2432S028R): ILI9341 320x240 display over SPI, resistive
XPT2046 touch on its own pins. See `platformio.ini` for the exact wiring.
