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
- A live MQTT connection to ThermoMaven's AWS IoT broker, with a one-time setup step:
  the broker wants a per-account client certificate, issued as a PKCS#12 bundle
  encrypted with a legacy scheme (RC2-40-CBC + indefinite-length BER) the ESP32's
  mbedTLS build can't parse. Extract it to plain PEM once with `openssl` (the
  certificate itself is valid for years, so this shouldn't need redoing often) and
  paste the cert and key into the two text boxes on the settings page:
  ```
  openssl pkcs12 -legacy -in cert.p12 -passin pass:<p12Password> -clcerts -nokeys | \
    sed -n '/-----BEGIN CERTIFICATE-----/,/-----END CERTIFICATE-----/p'
  openssl pkcs12 -legacy -in cert.p12 -passin pass:<p12Password> -nocerts -nodes | \
    sed -n '/-----BEGIN PRIVATE KEY-----/,/-----END PRIVATE KEY-----/p'
  ```
  (`/debug/tmcert`, once logged in, returns the `p12Url` and `p12Password` to fetch the
  bundle with.) With that done, live current/grill/target/cooking-state data flows in
  over MQTT right after a fresh boot.

What's still unreliable: **reconnecting** after that first MQTT connection drops.
Rather than a crash, it now hits `RSA - BIGNUM - Memory allocation failed` during the
handshake's private-key operation -- `free_heap` is consistently healthy (not
exhausted) when this happens, so it's heap *fragmentation*: a 2048-bit RSA operation
needs a large contiguous block, and other allocations elsewhere (JSON parsing, web
requests) apparently prevent one from reliably being available on a later attempt. A
`.stop()` before reconnecting and backing off between attempts both help some but
don't eliminate it. Needs either reducing what else is sharing the heap around a
reconnect, or tuning mbedTLS's RSA workspace -- tracked as a follow-up. Home Assistant
mode is unaffected either way and remains the default.

## Pins / board

Standard 2.8" CYD (ESP32-2432S028R): ILI9341 320x240 display over SPI, resistive
XPT2046 touch on its own pins. See `platformio.ini` for the exact wiring.
