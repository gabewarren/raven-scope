# RavenScope

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: light)" srcset="docs/social-card-light.png">
    <source media="(prefers-color-scheme: dark)" srcset="docs/social-card-dark.png">
    <img src="docs/social-card-dark.png" alt="RavenScope — WiFi motion radar" width="100%">
  </picture>
</p>

<p align="center">
  <img alt="Python 3.8+" src="https://img.shields.io/badge/python-3.8%2B-3776AB?logo=python&logoColor=white">
  <img alt="Dependencies: none" src="https://img.shields.io/badge/dependencies-none-2fe3cf">
  <img alt="Platforms" src="https://img.shields.io/badge/platforms-macOS%20%7C%20Linux%20%7C%20Windows-8a7dff">
  <img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-22c55e">
</p>

> **Turn the WiFi you already have into a live motion, presence & through-wall radar — zero extra hardware, zero pip dependencies.**

RavenScope watches the signal strength (RSSI) of the access points around a laptop and the tiny fluctuations a moving body imprints on those radio waves. A person moving through the space changes the multipath environment between the laptop and every nearby router or repeater; RavenScope's DSP pipeline pulls that signal out of the noise and turns it into a live readout of an empty / still / moving / active room, a coarse left-center-right direction estimate, and an anomaly alarm — all rendered on a frosted-glass dashboard in the browser.

Because WiFi travels through interior walls, a body in the radio path registers even when it isn't in line of sight — so RavenScope picks up **coarse motion on the other side of an interior wall**, off the routers already in the building. That's the genuinely surprising part, and it's real. The capability section below explains exactly how far it goes, and where it stops.

It runs entirely on commodity hardware using only the Python standard library, and it's built to be forked and extended.

**See it running** — detecting movement, then escalating to continuous activity. macOS, built-in WiFi, a single live access point, no extra hardware:

![RavenScope detecting motion](docs/dashboard-motion.png)

![RavenScope escalating to continuous activity](docs/dashboard-active.png)

## Quick start

Requires Python 3.8+ and nothing else — no `pip install`, no compiler, no downloads.

```bash
git clone https://github.com/tmanish/raven-scope.git
cd raven-scope
python3 -m ravenscope
```

The dashboard opens at **http://localhost:8731**. To preview it on a machine with no WiFi (a physics simulator, not real sensing):

```bash
python3 -m ravenscope --simulate
```

## What it can and cannot do — honestly

RavenScope uses **commodity WiFi RSSI**, which is what's available with no extra hardware. RSSI is coarse. Here is the truthful capability table:

| Capability | Status | Notes |
|---|---|---|
| Presence (room empty vs occupied) | ✅ Live | RSSI variance rises when a body perturbs multipath |
| Motion energy (how much movement) | ✅ Live | Windowed RMS of detrended RSSI across all links |
| Activity level (still / moving / active) | ✅ Live | Hysteretic state machine over fused motion energy |
| Coarse through-wall motion | ✅ Live\* | WiFi passes through interior walls; a body in the path still shows up |
| Coarse direction (left / center / right) | ✅ Live\* | Needs several visible APs; meaningless on a single-AP link |
| Anomaly alarm (sudden change) | ✅ Live | Robust z-score with debounce + cooldown |
| Breathing / heart rate | 🔒 Locked | Requires fine-grained **CSI**, not available from commodity RSSI |
| Pose / skeleton | 🔒 Locked | Requires CSI + a trained model (e.g. an ESP32-S3 CSI feed) |
| Through-wall *imaging* / counting / ID | 🔒 Locked | Requires CSI hardware; RSSI can't localize, image, or identify |

**\* About the through-wall and direction rows.** What RavenScope detects is *coarse motion and presence* — "something moved," not "who, where, or how many." Reliability swings a lot with the environment: a body near the laptop↔AP path through a thin interior wall registers well; thick walls, distance, or movement that doesn't sit between the laptop and an access point fade into the noise fast. The strongest, most reliable case is movement that obstructs the line between the laptop and a router. Treat it as a coarse presence/motion sensor that happens to see through interior walls — not a through-wall camera.

The locked rows are **physically impossible from RSSI alone** — no software can recover them without channel-state information (CSI). RavenScope is honest about this in the UI rather than synthesizing a fake heartbeat. Attaching a ~$9 ESP32-S3 CSI source and installing the optional `ruview` extra lets RavenScope detect the CSI core and report that the tier is available (see [Extending RavenScope](#extending-ravenscope)).

## Usage

```bash
# Auto-detect the WiFi backend, calibrate, open the dashboard
python3 -m ravenscope

# Preview with the built-in physics simulator (no radio needed)
python3 -m ravenscope --simulate

# Headless / server box: don't open a browser, just serve
python3 -m ravenscope --headless --host 0.0.0.0 --port 8731

# Pick a backend explicitly
python3 -m ravenscope --backend linux       # nmcli / iw       (best multi-AP)
python3 -m ravenscope --backend windows      # netsh wlan       (good multi-AP)
python3 -m ravenscope --backend macos        # CoreWLAN / airport / wdutil / system_profiler
python3 -m ravenscope --backend ping         # universal fallback (gateway RTT jitter)
python3 -m ravenscope --backend esp32        # CSI from an ESP32, on USB or Wi-Fi (see below)

# Longer baseline calibration (default 30s)
python3 -m ravenscope --calibrate 45
```

It can also be installed as a console command with `pip install -e .`, after which `raven-scope` runs it directly.

### Calibration matters

For the first ~30 seconds RavenScope learns the room's *quiet* baseline. **Stay still or step out of the room during calibration.** A clean baseline is the difference between a crisp empty/occupied readout and a jumpy one — in testing, a clean calibration gave roughly a 5× separation between "quiet room" and "person moving" energy. If detection feels insensitive to gentle movement, recalibrate carefully, then consider lowering `StateConfig.motion_enter` in `state.py` (more sensitivity, more false triggers).

### A VPN can suppress detection

If RavenScope reads a signal but barely reacts to movement, **check whether a VPN is active** — it's a known confounder. A VPN doesn't touch the WiFi radio (so RSSI still reads), but it routes all IP traffic into a tunnel and adds a virtual interface (`utun` on macOS, `tun`/`tap` on Linux). That hurts sensing two ways: the `ping` backend's gateway round-trip now travels through the tunnel to a remote endpoint, so the local multipath jitter that encodes motion gets smoothed out; and the virtual interface can change which interface the OS reports as primary, leaving the reader with stale or empty data. Disabling the VPN restores normal behavior. (Observed on macOS: VPN on → muted/single-link; VPN off → full motion + neighbor signals.)

## How it works

```
WiFi RSSI (per access point)
   → Hampel despike (kill beacon-jitter outliers)
   → EMA baseline + detrend (remove slow drift, keep the wobble a body makes)
   → windowed RMS  → per-link motion energy
   → coherence gate (trust links that agree)
   → multi-AP trimmed fusion  → room motion energy + L/C/R sectors
   → hysteretic state machine  → EMPTY / STILL / MOTION / ACTIVE
   → robust z-score  → anomaly alarm
   → SQLite log + Server-Sent-Events → live browser dashboard
```

Every neighboring router or repeater is treated as a free radar illuminator: the more access points the laptop can see, the better the sectoring and the more robust the presence detection. RavenScope prefers backends that report **all** visible BSSIDs (`nmcli`, `netsh ... mode=bssid`) over ones that only see the connected AP.

### Per-OS notes

- **Linux** — `nmcli` for multi-AP scans, falls back to `iw`. Best multi-AP support.
- **Windows** — `netsh wlan show interfaces` plus `show networks mode=bssid`. Good multi-AP support.
- **macOS** — Apple removed the old `airport` tool, so RavenScope reads the **CoreWLAN** framework directly (through stdlib `ctypes` — still no dependencies, no sudo), which returns the connected AP's RSSI in a few milliseconds. macOS **redacts network names (SSID/BSSID)** unless the process has Location Services permission. RSSI still flows, so sensing works; without that permission RavenScope shows the connected network as hidden and cannot track neighbouring APs, so it runs on the single connected link. With it, neighbours from the system's periodic scan are added as extra illuminators and direction becomes meaningful — but they are slow to refresh, so the connected AP still does most of the live motion work. `system_profiler` remains as a last-resort fallback; it takes 10s+ per read on recent macOS. `--backend ping` remains a reliable universal alternative.
- **Anything** — `--backend ping` measures gateway round-trip-time jitter as a motion proxy. Lower fidelity, but works everywhere with no privileges.

## Dashboard

A single self-contained HTML page in an Apple-style frosted-glass idiom: translucent panels floating over an ambient aurora field, a live motion-energy waterfall, a circular "illuminator scope" showing each access point as a glowing blip with a radar sweep, per-AP signal sparkbars, a room-state panel, a left/center/right sector meter, an event log, a 24-hour occupancy heatmap, and capability chips showing which tiers are live vs locked. It consumes a live Server-Sent-Events stream, updates in real time with no polling, uses the system font stack (no web-font fetch), and respects `prefers-reduced-motion`.

## ESP32 CSI backend (optional hardware)

A laptop only reports RSSI: one number for the whole channel. An ESP32 can report **Channel State Information** instead — the amplitude of each OFDM subcarrier, about 25 times a second. A moving body reshapes that frequency response well before it shifts the total power, so this is a much more sensitive motion and presence signal than laptop RSSI.

What it changes, honestly: **better motion / presence / activity detection.** It does not, by itself, unlock breathing, heart rate, pose or imaging — nothing in RavenScope computes those yet. The dashboard shows the link as six sub-bands plus the total power, in dB rather than dBm because they are relative levels, not calibrated power. Those sub-bands are slices of one access point's spectrum, so the left / center / right direction meter is switched off with this backend. The board measures motion itself — how much the shape of the spectrum is changing, ten times a second — and RavenScope uses that number as the room's motion energy, so the dashboard and the board's own screen always show the same thing. In a recorded session it read a still room as EMPTY, sitting at a desk mostly as STILL and walking mostly as ACTIVE. A person holding perfectly still reads the same as an empty room. The per-sub-band bars come from RavenScope's own DSP with settings suited to CSI (`link_params` in `ravenscope/capture/esp32_csi.py`).

**Setup**

1. Flash the firmware in `firmware/esp32-csi/` (a [PlatformIO](https://platformio.org/) project). It supports a classic ESP32 (the default build) and the Waveshare ESP32-C6-LCD-1.47 (`pio run -e esp32c6-lcd147 -t upload`); both sense on 2.4 GHz. Other boards need a branch in `src/board.h`. This replaces whatever is on the board, so back it up first if you care about it:
   ```bash
   esptool --port /dev/cu.usbserial-XXXX --baud 115200 read-flash 0 0x400000 backup.bin
   cd firmware/esp32-csi && pio run -t upload
   ```
2. Put your network name and password in a `.env` file in the directory you run RavenScope from (it is git-ignored):
   ```
   ssid=YourNetwork
   password=YourPassword
   ```
3. Run it:
   ```bash
   python3 -m ravenscope --backend esp32
   ```

The board joins that network and pings the router; each reply is a frame whose CSI it reports. The password is sent to the board over the USB cable at startup and kept in its RAM only — it is never written to the board's flash. Use `--esp32-port` to pick the serial device and `--esp32-env` to point at a different credentials file.

**Untethered (optional).** The board is already on your network, so it does not need the USB cable for anything but power. Run once over USB with `--esp32-save`:

```bash
python3 -m ravenscope --backend esp32 --esp32-save
```

After that the board joins the network by itself whenever it has power — a wall charger or a power bank will do — and `python3 -m ravenscope --backend esp32` finds it on the network when no board is on USB (`--esp32-wifi` forces the network even if one is; `--esp32-wifi ADDRESS` skips discovery). What this costs, plainly:

- The network name and password are now stored in the board's flash, unencrypted. Someone who takes the board can read them out. `--esp32-forget` (over USB) erases them from that board; the key file stays, because other boards may share it.
- The board streams only to a computer holding a random key made during `--esp32-save` and kept in `~/.ravenscope/esp32.key`. That stops other devices on your network from subscribing, but the stream itself is not encrypted or signed: it is as private as the rest of your local network.
- The computer finds the board with a UDP broadcast on port 8732, so both must be on the same network, and one computer at a time can receive.

**More than one sensor.** RavenScope uses a board on USB and every board it finds on the network together; run `--esp32-save` on each board you want untethered, and they all share the one key. Each board's links are named after it (`ESP32-C6 a1b2 · band 3`), and the room's motion energy is the highest any board reports. A board whose link to the router is too weak delivers frames in fits and starts — below about 8 a second its readings are left out while a healthier board is reporting. The board's own screen shows its frame rate; around 24 a second is healthy. To make that less likely the firmware refuses the slow 802.11b rates, whose frames carry no CSI.

Without a password (`--esp32-ssid NAME` or no `.env`) the board only listens passively to an access point. That needs no credentials but is usually too sparse to be useful: 2.4 GHz beacons are normally sent with 802.11b modulation, which carries no CSI.

On the ESP32-2432S028 "Cheap Yellow Display" (ILI9341) and the Waveshare ESP32-C6-LCD-1.47 (ST7789) the firmware also draws a status screen: whether it is on Wi-Fi and which network, channel, signal strength and frame rate, a live bar graph of the subcarrier amplitudes, and a motion meter. That screen runs on the board alone, so it shows the board is alive even when RavenScope is not running. `firmware/esp32-csi/tools/gen_font.py` regenerates its fonts.

The ESP32 senses the path between **itself** and the router, so place it where people cross that line — ideally across the room from the router, not beside it.

## Extending RavenScope

RavenScope is built to be forked and extended. Two clean seams:

**Add a new radio or platform** — implement the `CaptureBackend` interface in `ravenscope/capture/base.py`. A backend's only job is to return a `Sample` (a `bssid → RSSI` dict, optionally with SSIDs and the primary BSSID) each time `read()` is called; the engine handles timing, DSP, fusion, and state. Register it in `ravenscope/capture/__init__.py`. Use `linux.py` / `windows.py` / `ping.py` as templates.

**Wire in a real CSI source to unlock the locked tiers** — `ravenscope/capture/ruview_csi.py` probes for the RuView / `wifi-densepose` core and reports whether the CSI extractors are importable. Attaching an ESP32-S3 (or other CSI hardware) and feeding its Channel State Information into those extractors makes the breathing / heart-rate / pose / through-wall-imaging capabilities physically possible. RavenScope never fakes them from RSSI; it lights them up only when a genuine CSI stream exists.

Other good places to tinker: thresholds and hysteresis in `state.py`, the despike/detrend/energy DSP in `dsp.py`, and the multi-AP fusion + sectoring in `fusion.py`.

## Privacy

Everything runs locally. RavenScope never sends data anywhere. The optional SQLite log lives in a file the user controls (`--db PATH`, or `--no-store` to disable it). It records only signal statistics and state — never packet contents, never who is connected. No camera, no microphone, no wearable.

## Credits & acknowledgments

RavenScope was inspired by, and implements the RSSI sensing tier described in, the [**RuView**](https://github.com/ruvnet/ruview) WiFi-sensing project by [@ruvnet](https://github.com/ruvnet). RuView articulates the "any WiFi / no hardware" tier (coarse RSSI-based presence and motion) alongside its CSI-based tiers, and the idea of treating neighboring routers as free radar illuminators comes from that work.

For precision about what this repository contains: RavenScope's DSP pipeline, state machine, fusion, server, and dashboard are an **independent, from-scratch implementation using only the Python standard library** — no RuView source code is vendored or copied here. The only point of contact is the optional `ruview_csi.py` probe, which *imports* the `ruview` / `wifi-densepose` package **only if it has been installed separately**, to detect a CSI core; that package is not a dependency and is not bundled. Work that builds on the CSI tier via RuView should credit and follow the license of the RuView project for that portion.

## License

MIT — see [LICENSE](LICENSE).
