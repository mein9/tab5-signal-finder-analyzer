# Signal Finder & Analyzer for the M5Stack Tab5

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

A "hot / cold" finder for Bluetooth and Wi-Fi devices, for the M5Stack Tab5
(ESP32-P4 with an ESP32-C6 radio chip). Pick a device from the list, then walk
toward it: the signal number, meter, beeps and colour all get stronger as you
get closer. Made for finding things like a dropped earbud, a tracker tag, or a
hidden access point.

**Works with the [M5Launcher](https://github.com/bmorcelli/Launcher):** install
it from the SD card, launch it from the Launcher, and the Launcher still comes
up first at every power-on.

| | | |
| --- | --- | --- |
| ![Device list](docs/screenshots/list.png) | ![Hot / cold finder](docs/screenshots/finder.png) | ![Sweep radar](docs/screenshots/sweep-radar.png) |
| Device list | Hot / cold finder | Sweep radar |
| ![Tracker alert, with a pinned and renamed device](docs/screenshots/tracker-alert.png) | ![Colour view](docs/screenshots/color-view.png) | ![Rename keyboard](docs/screenshots/rename.png) |
| Tracker alert, with a pinned and renamed device | Colour view | Rename keyboard |
| ![Wi-Fi networks](docs/screenshots/wifi.png) | ![Wi-Fi channel chart](docs/screenshots/channels.png) | ![Volume slider](docs/screenshots/volume.png) |
| Wi-Fi networks | Wi-Fi channel chart | Volume slider |
| ![Phone bands](docs/screenshots/phone-bands.png) | ![Following one phone band](docs/screenshots/phone-finder.png) | ![More screen](docs/screenshots/more.png) |
| Phone bands | Following one phone band | More screen |
| ![Error report pop-up](docs/screenshots/error-report.png) | ![Copy to SD window](docs/screenshots/copy-to-sd.png) | ![Pocket mode](docs/screenshots/pocket-mode.png) |
| Error report pop-up after a crash | Copy to SD window | Pocket mode |

Portrait works too:

| | | |
| --- | --- | --- |
| ![Device list, portrait](docs/screenshots/portrait-list.png) | ![Finder, portrait](docs/screenshots/portrait-finder.png) | ![Sweep radar, portrait](docs/screenshots/portrait-sweep-radar.png) |

All screenshots were taken in demo mode, so every device name, network name,
address and reading in them is made up.

## What it does

**Finding**

- **Device list** - Bluetooth LE devices nearby, strongest first. Recognises
  AirPods and Beats (with model), Find My items (AirTags etc.), Tile, Galaxy
  SmartTag, Google Fast Pair earbuds, and Apple, Samsung and Windows devices.
- **Wi-Fi section** - 2.4 GHz networks, found the same way. While you track
  one, the scanner stays on its channel for faster updates.
- **Hot / cold screen** - big signal reading, warmer / colder trend, meter,
  30-second graph, and Geiger-style beeps that speed up as you close in.
- **Sweep radar** - turn in a circle holding the Tab5; the motion sensor maps
  signal strength to direction and points at the strongest.
- **Colour view** - the whole screen goes from blue (far) to red (close), with
  no sound, for quiet places.

**Phone bands (optional, needs an RTL-SDR dongle)**

- **Phone section** - with an RTL-SDR plugged into the Tab5's USB-A port, shows
  how strongly phones are transmitting on each US mobile band (600, 700, 850
  and 1700 MHz; 1900 MHz is outside an RTL-SDR's range).
- **Follow a band** - tap one for the same hot / cold screen, measured as dB
  above that band's quiet level.
- It measures signal strength only. Nothing is demodulated or decoded, so it
  cannot tell whose phone it is or what is being sent. Phones transmit in
  bursts; a call or a speed test on the phone you are looking for makes it
  much easier to find.

**Keeping track**

- **Pin and rename** - pin a device to the top of the list and give it your own
  name.
- **Left-behind alarm** - alarms if a chosen device hasn't been heard for a
  minute.
- **Tracker alert** - warns if an AirTag (separated from its owner), Tile or
  SmartTag stays near you for 10+ minutes while the Tab5 is being carried.
- **New-device watch** - mark the surroundings as normal, then get an alert
  when a new Bluetooth device shows up.
- **Alert history** - past alerts since power-on, newest first.
- **Pocket mode** - locks the touch screen (hold a circle for two seconds to
  unlock) while scanning, alerts and alarms keep running.

**Tools**

- **Wi-Fi channel chart** - networks per channel, and the least crowded of
  channels 1, 6 and 11.
- **Log to SD card** - writes what it hears to `FINDLOG/LOGnnnnn.CSV` every
  10 seconds.
- **Clock** - set the date and time once; the Tab5's clock chip keeps it and it
  stamps the SD log and alerts.
- **Battery saver** - dims the screen and slows redraws after a minute without
  a touch.
- Volume slider, scan on / off, and four screen orientations (landscape and
  portrait, each either way up).
- **Power off** - switches the Tab5 off from the More screen.
- **Launcher** - More > Launcher leaves the app and starts the M5Launcher
  (tap twice to confirm). Shown when the app was installed with the Launcher.
- **Copy to SD** - More > Copy to SD opens a window explaining what it does:
  it writes the installed version onto the SD card as `signal_finder.bin`
  (checked against what is in flash), so the card always has the version you
  are running. If an older copy under a previous name is on the card, the
  window offers to delete it too; that is off unless you switch it on. A PC
  can do the same by sending `sdcopy` (or `sdclean`, to delete older copies)
  over the USB serial port.
- **Keyboard** - with the M5Stack Tab5 Keyboard attached, the whole app works
  without touching the screen. The arrow keys move a highlight to the nearest
  button in that direction and Enter presses it; in the lists they move through
  the rows. Esc is Back. Typing goes straight into the Rename screen.
  Shortcuts on the list: Tab next section, 1 / 2 / 3 filters, M More, Space
  scan on/off. On the hot / cold screen: P pin, A alarm, R rename, C colour
  view, S sweep radar.
- **Error reports** - if the app ever crashes, the next start offers to save a
  report to the SD card (`FINDLOG/ERRnnnnn.TXT`, plus the raw crash dump as
  `CORnnnnn.BIN`). You
  can also save one any time from the More screen. Reports hold app logs, crash
  details and settings, and no names or addresses of nearby devices or
  networks. If you hit a problem, attach one to a GitHub issue.

## Limits worth knowing

- Signal strength is a rough guide, not a distance. Walls, bodies and
  reflections move it around; trust the trend over a few seconds.
- Find My items never broadcast their name - only an anonymous, changing key -
  so they show as "Find My item". Nothing nearby can read the name.
- Phones, AirPods and Find My items near their owner change address every few
  minutes. AirPods are followed by model instead; a nickname on other rotating
  devices only lasts until the address changes.
- The Tab5's radio only hears 2.4 GHz Wi-Fi.
- The tracker alert uses the motion sensor to tell whether you are moving, so
  smooth travel (a car on a motorway) may not count as movement.
- The app only listens. It never connects to, pairs with, or sends anything to
  the devices it lists. The SD log stays on the card.
- The phone-band readings are relative, not calibrated power. Other
  transmitters share some of these frequencies, and a full sweep of all bands
  takes about ten seconds.

## Hardware

- M5Stack Tab5. Built and tested on a unit with ESP32-P4 chip revision v1.3
  and the ST7121 display panel.
- The ESP32-C6 radio chip must run ESP-Hosted firmware **with Bluetooth
  enabled**. Tested with 2.12.13 and 3.0.6. Some firmware (for example a
  Wi-Fi-only build) leaves Bluetooth off. If the app finds that, it offers to
  install a Wi-Fi + Bluetooth build over the internal link. That build is
  included as `main/c6_radio_fw.bin`; it is Espressif's ESP-Hosted 2.12.13
  `slave` example (Apache-2.0) built for the ESP32-C6 with its default
  settings.
- Why 2.12.13 and not 3.x: apps built on ESP-Hosted 2.x, such as the
  M5Launcher, cannot talk to 3.x firmware on the radio chip (their Wi-Fi stops
  working), while this app works with both. The USB serial command `radiofw`
  sends the bundled firmware to the radio chip at any time, for example after
  another app has moved it to 3.x.
- Optional: the M5Stack **Tab5 Keyboard** (I2C address 0x6D on G0 / G1). It is
  found automatically, also when attached while the app is running.
- For the Phone section: an RTL-SDR dongle in the Tab5's USB-A port. Tested
  with the **RTL-SDR Blog V4**. The driver also lists the Blog V3 and V4 Lite,
  Nooelec SMArt v5 and E4000 dongles, but those are untested here.

## Install

Take `signal_finder.bin` from the releases page (or build it), then either:

- copy it to the SD card and install it with the
  [M5Launcher](https://github.com/bmorcelli/Launcher), or
- flash it as the only app. This overwrites the boot loader, partition table
  and whatever app is installed:

```
python -m esptool --chip esp32p4 write_flash 0x2000 build/bootloader/bootloader.bin 0x8000 build/partition_table/partition-table.bin 0x10000 build/signal_finder.bin
```

The app needs about 2.7 MB, so the Launcher app slot must be at least that big.
Tested with the Launcher on a Tab5: installing from the SD card, launching
from the Launcher's app list, and returning to the Launcher at power-on.

Under the Launcher, a power-on shows the Launcher first, as it should. Two
quirks are handled for that:

- Some Tab5 units report a watchdog reset instead of a plain power-on when
  switched on, so the Launcher's boot loader starts the installed app directly.
  When this app sees it was started that way, it makes the Launcher the boot
  target and restarts into it. Choosing the app in the Launcher brings you
  back. (The Launcher starting the app looks the same to the chip, so the app
  uses the Launcher's "init" flag to tell the two apart.)
- The Launcher keeps a flag that makes every other start skip its own screen.
  This app clears it.

## Build

Needs ESP-IDF v5.5.x.

```
idf.py set-target esp32p4
idf.py build
```

On Windows, `build.ps1` does the same and sets a short component cache path
(ESP-Hosted's nested file names overflow the 260-character path limit
otherwise).

Dependencies are fetched by the IDF component manager: `esp_hosted` 3.0.6,
`esp_wifi_remote`, `M5Unified` and `M5GFX`.

### Phone bands: the optional RTL-SDR driver

The Phone section uses [esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr),
a USB host driver for RTL-SDR dongles on the ESP32-P4. It is licensed
**AGPL-3.0-only** and is deliberately not part of this repository. To build it
in, put it in `components/esp_rtl_sdr` before building:

```
git clone https://github.com/hardcoreerik/esp-rtl-sdr.git components/esp_rtl_sdr
```

Developed against commit `bf99e997` (driver 0.9.6), with an RTL-SDR Blog V4.
The driver also lists the Blog V3 and V4 Lite, Nooelec SMArt v5 and E4000
dongles as supported. Without that folder the app builds and runs normally and
the Phone section says the driver isn't included. If you add or remove the
folder after a first build, run `idf.py reconfigure` so the build notices.

### Demo mode

`idf.py -DFINDER_DEMO=1 build` makes a build that shows made-up devices,
networks and phone-band activity instead of scanning. The screenshots here
were taken with it. Build again with `-DFINDER_DEMO=0` to go back.

## How the screen stays fast

The Tab5's panel is natively portrait and its frame buffer is in external RAM.
Letting the graphics library rotate each landscape frame in software took about
650 ms. Instead, frames are drawn the way you hold the Tab5 into one of two buffers, and a
background task uses the ESP32-P4's PPA hardware to rotate the finished buffer
into the display and clear it for reuse while the next frame is drawn. That
gives about 17 frames a second.

## On-device tiny AI

Four SVD-compressed pure-integer (`int8`/`int16`) models run locally on the ESP32-P4 (**1.65 KB / 1,690 bytes combined** in `main/signal_ai_weights.h`, sub-millisecond inference, no cloud or network access):

- **RTL-SDR RF burst classifier (`sdr.cpp`):** Computes a 64-point FFT and 12 envelope/spectral features (PAPR, kurtosis, spectral flatness, occupied bandwidth, phase-derivative statistics, burst duty cycle) on detected phone-band bursts to classify **LTE/5G phone uplink**, **Narrowband FM / voice**, **ISM / FSK / LoRa**, **CW / spur**, or **Background noise** (93.8% quantized holdout accuracy), showing a live signal-type badge on the Phone list and detail screens.
- **Behavioral tracker scorer (`devices.cpp`, `alerts.cpp`):** Scores nearby BLE devices (`0–100%` following likelihood) from sustained presence, IMU motion episodes, RSSI variance, advertisement cadence, and surrounding device turnover—highlighting high-risk devices (`FOLLOW %`) and raising alerts for persistent **unknown/custom BLE trackers** in addition to AirTag, Tile, and SmartTag, with a passive behavioral signature to deduplicate across MAC rotations.
- **Sweep radar multipath denoiser (`ui.cpp`):** Replaces raw argmax bearing with a 4-iteration IRLS Huber-weighted 2-harmonic cardioid fit paired with an SVD confidence/uncertainty estimator—cutting median bearing error from 45.4° to 25.6° under multipath spikes, drawing a live `±deg` uncertainty cone on the radar rim, warning on multipath echoes, and displaying an estimated distance band (`< 1 m` .. `> 10 m`) on the Hot / Cold screen.
- **Unknown BLE device fingerprinter (`devices.cpp`):** Classifies unnamed/unknown BLE advertisements into **Phone / laptop**, **Audio / earbuds**, **Wearable / watch**, **Smart home / IoT**, **Beacon / tracker**, or **Vehicle / OBD** (94.4% quantized holdout accuracy) from passive AD-type bitmasks, payload entropy, flags, TX power, and cadence.

## Source layout

| File | What it holds |
| --- | --- |
| `main/main.cpp` | Start-up |
| `main/ble_scan.cpp` | ESP-Hosted link, Bluetooth scanning, radio-chip update |
| `main/wifi_scan.cpp` | Wi-Fi scanning |
| `main/devices.cpp` | Device table, advertisement parsing, signal history |
| `main/signal_ai.cpp` | On-device tiny AI inference (RF FFT classifier, tracker scorer, Huber radar denoiser, BLE fingerprinter) |
| `main/signal_ai_weights.h` | 1.65 KB SVD-compressed `int8`/`int16` model weights |
| `main/saved.cpp` | Pinned / renamed / alarmed devices, stored in flash |
| `main/alerts.cpp` | Tracker, new-device and left-behind alerts |
| `main/sdlog.cpp` | SD card log |
| `main/clock.cpp` | Date and time |
| `main/sdr.cpp` | Phone-band meter (RTL-SDR) |
| `main/errlog.cpp` | Error log and crash reports |
| `main/selfcopy.cpp` | Copy the app to the SD card; USB commands |
| `main/kbd.cpp` | Tab5 Keyboard (I2C) |
| `main/demo.cpp` | Demo mode |
| `main/ui.cpp` | All screens |

## License

The code in this repository is released under [MITNC-1.0](LICENSE) (`LicenseRef-MITNC-1.0`) — permissive MIT-style terms for everyone except Anthropic, PBC. See [LICENSE](LICENSE).

Two things it works with have their own licenses:

- `main/c6_radio_fw.bin` is a build of Espressif's ESP-Hosted co-processor
  firmware (Apache-2.0).
- The optional `esp_rtl_sdr` driver is `AGPL-3.0-only` and is not included in
  this repository. Because `MITNC-1.0` is not AGPL-compatible, firmware images
  built with `esp_rtl_sdr` are for local/personal use only and cannot be
  redistributed as combined binaries under `MITNC-1.0` (builds without
  `esp_rtl_sdr` are unaffected). Earlier releases published under MIT remain
  subject to MIT as distributed.
