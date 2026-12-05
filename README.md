# CYD ThermoMaven Display

A desk display for a [ThermoMaven](https://www.thermomaven.com/) G1 meat thermometer on an
ESP32 "Cheap Yellow Display" (CYD) or Freenove display board: current probe temperature,
target temperature and cooking state, with a tap on the target to change it.

![The display on the Freenove 4-inch board, in standalone mode](docs/screenshot.png)

*Sample readings, captured from the board's own `/screen.bmp` mirror.*

It has two data-source modes, picked on the settings page:
- **Home Assistant** -- talks to HA's local REST API, via the fixed
  [ThermoMaven-ha](https://github.com/djiesr/ThermoMaven-ha) integration.
- **Standalone** (the default) -- talks to the ThermoMaven cloud account directly, no Home Assistant
  required: live probe/grill/target temperatures, probe and base battery levels, and
  target changes from the touch screen. See [Standalone mode](#standalone-mode) below.

## Install

**Easiest: the [web installer](https://grey-lancaster.github.io/Thermomaven/)** -- Chrome or Edge
on a computer, board plugged in by USB, click Install. Releases cover the **Freenove ESP32
Display 4.0-inch** (`cyd40`), the **2.8" yellow CYD** (ESP32-2432S028, `cyd`), the **Freenove
FNK0104S 4.0" ESP32-S3** (`freenove4`), and the **Freenove FNK0104B/AB 2.8" ESP32-S3**
(`freenove28`).

Every [release](https://github.com/Grey-Lancaster/Thermomaven/releases/latest) also has, per board:
- `ThermoMaven-<board>-factory.bin` -- the complete image, flashed at offset 0
  (`esptool.py --chip esp32 write_flash 0x0 ThermoMaven-cyd40-factory.bin`).
- `ThermoMaven-<board>-update.bin` -- the app alone, for a display that's already running:
  upload it at `http://thermomaven.local/update` to keep WiFi and settings.

Releases are built by GitHub Actions (`.github/workflows/build.yml`) when a `v*` tag is
pushed; the tag must match `FW_VERSION` in `src/main.cpp`.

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
5. Tap the probe or grill temperature to see a graph of the last 8 hours (one sample a
   minute; resets on reboot), with axis labels for both temperature and clock time. The
   same graph is on the web page too, at `/graph` -- its clock labels use your browser's
   own timezone, but the on-screen graph has no such thing and needs a time zone picked on
   the settings page (next section) to label its own clock axis correctly.

## Settings page

`http://thermomaven.local` also has:
- **Temperature graph** (`/graph`) -- the same probe/grill history as the on-screen one.
- **Time zone**, a dropdown (4 US zones, plus UTC/UK/Central Europe/India/Japan) -- only
  used to label the *device's own* graph's clock axis; daylight saving applies itself on
  the right date. The web page's graph instead uses your browser's own timezone automatically.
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

## Standalone mode

Reverse-engineered from [djiesr/ThermoMaven-ha](https://github.com/djiesr/ThermoMaven-ha),
the same integration Home Assistant mode depends on. Switch **Data source** to
**Standalone** on the settings page and fill in your ThermoMaven account email,
password, and region (US, UK, DE, etc.).

It takes about 20 seconds after power-on to connect (the screen counts down, then shows
"ThermoMaven connected"). Tapping the target sends the new temperature to the running
cook through ThermoMaven's REST command API; the live link drops for a few seconds while
it does, then reconnects.

How it works:
- Login and device discovery over ThermoMaven's plain REST API.
- `/debug/tmlogin` forces a fresh login + device lookup and reports exactly what
  happened (useful for checking your account credentials are right).
- A live MQTT connection to ThermoMaven's AWS IoT broker, with a one-time setup step:
  the broker wants a per-account client certificate, issued as a PKCS#12 bundle
  encrypted with a legacy scheme (RC2-40-CBC + indefinite-length BER) the ESP32's
  mbedTLS build can't parse. **Easy way:** after saving your email and password, press
  **Get certificate automatically** on the settings page. The board downloads the
  bundle, your browser unpacks it (with [node-forge](https://github.com/digitalbazaar/forge),
  loaded from a CDN, so the browser needs internet access) and saves the certificate
  and key back to the board. The certificate is valid for years, so this is a one-off.
  **By hand:** extract it to plain PEM with `openssl` and paste the cert and key into
  the two text boxes under "Or paste them by hand":
  ```
  openssl pkcs12 -legacy -in cert.p12 -passin pass:<p12Password> -clcerts -nokeys | \
    sed -n '/-----BEGIN CERTIFICATE-----/,/-----END CERTIFICATE-----/p'
  openssl pkcs12 -legacy -in cert.p12 -passin pass:<p12Password> -nocerts -nodes | \
    sed -n '/-----BEGIN PRIVATE KEY-----/,/-----END PRIVATE KEY-----/p'
  ```
  (`/debug/tmcert`, once logged in, returns the `p12Url` and `p12Password` to fetch the
  bundle with.) With that done, live current/grill/target/cooking-state data flows in
  over MQTT right after a fresh boot.

**Reconnecting** after that first MQTT connection drops used to be unreliable, hitting
`RSA - BIGNUM - Memory allocation failed` during the handshake's private-key operation --
`free_heap` was consistently healthy (not exhausted) when this happened, so it's heap
*fragmentation*: the TLS handshake needs a large *contiguous* block (this board's
precompiled Arduino-ESP32 core fixes mbedTLS's SSL record buffers at 16KB in + 16KB out,
plus a few more KB for X.509 parsing and the RSA op itself), and there's no PSRAM here to
fall back on, nor a way to shrink those fixed buffers without rebuilding the whole
framework from source. A `.stop()` before reconnecting and backing off between attempts
both help, but neither eliminates it once the heap gets bad enough.

Since nothing at this firmware's level can defragment the heap once it's fragmented, the
fix is a watchdog, not a cure: `tmPoll()` skips a reconnect attempt entirely (rather than
burn through a doomed handshake) whenever `ESP.getMaxAllocHeap()` is below a safe floor,
and if MQTT stays disconnected for more than 3 minutes *while* that floor isn't met, the
device does a clean `ESP.restart()` -- WiFi, the saved account login, and all NVS
settings survive the reboot, so this costs a few seconds of blank screen, not a re-setup.
A plain WiFi/internet outage (which doesn't by itself fragment the heap) doesn't trigger
this; it just keeps retrying normally until the network's back. Check `/debug/tmstatus`'s
`max_alloc_heap` / `free_heap` fields to see the gap between total free memory and the
largest actual block live, and `stage_at_last_boot` (reads `watchdog:restartFragmented`
when this is what caused the last reboot) to confirm it fired. Home Assistant mode is
unaffected either way.

## Pins / board

Four boards are supported, selected by PlatformIO environment (`pio run -e <env>`):

- **`cyd`** -- standard 2.8" CYD (ESP32-2432S028R): ILI9341 320x240 display over SPI,
  resistive XPT2046 touch on its own pins.
- **`cyd40`** -- Freenove 4.0" LCD Display, ESP32-32E: ST7796 480x320 display, resistive
  XPT2046 touch sharing the TFT's own SPI bus (not on dedicated pins like `cyd`).
- **`freenove4`** -- Freenove FNK0104S 4.0" ESP32-S3 display (ESP32-S3-WROOM-1-N16R8, 8MB
  octal PSRAM, 16MB flash): same ST7796 480x320 panel as `cyd40`, but a different chip
  (ESP32-S3, not plain ESP32) with capacitive FT6336U touch over I2C instead of resistive
  touch -- no calibration needed, since it reports absolute panel coordinates directly.
  Its panel has no MISO/readback wire, so `/share` and `/screen.bmp` aren't available.
- **`freenove28`** -- Freenove FNK0104B/AB 2.8" ESP32-S3 display: same ESP32-S3-WROOM-1-N16R8
  chip and capacitive FT6336U touch as `freenove4`, but a 2.8" ILI9341 320x240 panel (like
  `cyd`'s, same physical size) with a working MISO wire, so `/share`/`/screen.bmp` work.

See `platformio.ini` for the exact wiring (SPI/I2C pins, flash settings) for each board.
