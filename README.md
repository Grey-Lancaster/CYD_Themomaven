# CYD ThermoMaven Display

A desk display for a [ThermoMaven](https://www.thermomaven.com/) G1 meat thermometer on a
~$15 ESP32 "Cheap Yellow Display" (CYD) board: current probe temperature, target
temperature and cooking state, with a tap on the target to change it.

It has two data-source modes, picked on the settings page:
- **Home Assistant** (the default) -- talks to HA's local REST API, via the fixed
  [ThermoMaven-ha](https://github.com/djiesr/ThermoMaven-ha) integration.
- **Standalone** (work in progress) -- talks to the ThermoMaven cloud account directly,
  no Home Assistant required. See [Standalone mode](#standalone-mode-work-in-progress)
  below for what currently works.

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

## Standalone mode (work in progress)

Reverse-engineered from [djiesr/ThermoMaven-ha](https://github.com/djiesr/ThermoMaven-ha),
the same integration Home Assistant mode depends on. Switch **Data source** to
**Standalone** on the settings page and fill in your ThermoMaven account email,
password, and region (US, UK, DE, etc.).

What works today:
- Login and device discovery over ThermoMaven's plain REST API.
- `/debug/tmlogin` forces a fresh login + device lookup and reports exactly what
  happened (useful for checking your account credentials are right).

What doesn't work yet: **live probe readings and remote target-temperature control**.
Those only arrive over ThermoMaven's AWS IoT MQTT broker, authenticated with a
per-device client certificate the REST API hands out as a PKCS#12 bundle (fetched, then
converted to a PEM cert+key). That MQTT/mutual-TLS layer is a separate, much bigger
piece of work and isn't built yet -- until it is, standalone mode will log in and find
your device, but the display stays at "--" / "NO COOK DATA". Home Assistant mode is
unaffected either way and remains the default.

## Pins / board

Standard 2.8" CYD (ESP32-2432S028R): ILI9341 320x240 display over SPI, resistive
XPT2046 touch on its own pins. See `platformio.ini` for the exact wiring.
