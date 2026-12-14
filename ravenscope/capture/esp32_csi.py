"""ESP32 CSI capture over USB serial.

A laptop's WiFi driver only exposes RSSI: one number for the whole channel. An
ESP32 running the firmware in `firmware/esp32-csi/` reports Channel State
Information instead: the amplitude of each of the 64 OFDM subcarriers, for
every frame it hears from one access point. A moving body changes the *shape*
of that frequency response long before it moves the total power, so CSI is a
far more sensitive motion signal than RSSI.

The firmware has two modes. Given a network name and password it joins that
network and pings the router 25 times a second, so the router's replies give a
steady CSI stream. With no password it only listens to whatever an access point
happens to transmit, which is often too sparse to be useful (2.4 GHz beacons
are usually sent with 802.11b modulation, which carries no CSI).

The password is sent to the board over the USB cable each time RavenScope
starts and is held in the board's RAM only: it is never written to its flash.

The firmware also measures motion itself: ten times a second it reports how
much the spectrum's shape is changing, the same number its on-board display
shows. That number is passed through as the room's motion energy, so the
dashboard and the board always agree, and the dashboard reacts within a tick
instead of after the several seconds the per-link DSP needs.

To show the links on the dashboard (one dBm-like value per link), the 51 usable
subcarriers are grouped into a few sub-bands and each sub-band is presented as
its own link: its level relative to the frame's mean amplitude, which cancels
the receiver's automatic gain, offset by the smoothed RSSI so the numbers sit
on a familiar scale. Those values are decibels, not calibrated power, so the
unit is reported as "dB" rather than "dBm". The links are slices of one access
point's spectrum, not separate access points, so they carry no direction.
Stdlib only: the serial port is driven with termios.
"""

from __future__ import annotations

import glob
import math
import os
import select
import threading
import time
from typing import List, Optional, Tuple

from .base import CaptureBackend, Sample

try:  # POSIX only; on Windows the backend reports itself unavailable
    import termios
except ImportError:  # pragma: no cover
    termios = None

_PORT_GLOBS = (
    "/dev/cu.usbserial*", "/dev/cu.wchusbserial*", "/dev/cu.SLAB_USBtoUART*",
    "/dev/cu.usbmodem*", "/dev/ttyUSB*", "/dev/ttyACM*",
)

# The legacy long training field arrives as 64 bins: subcarriers 0..31 then
# -32..-1. Bin 0 is DC, bins 27..37 are guard carriers, and the ESP32 marks the
# first two bins unreliable. What is left, in frequency order, is -26..-1 and
# +2..+26.
_USABLE_BINS = list(range(38, 64)) + list(range(2, 27))
_N_BANDS = 6
_RSSI_KEY = "csi-rssi"


def _band_slices(n_bins: int, n_bands: int) -> List[Tuple[int, int]]:
    edges = [round(i * n_bins / n_bands) for i in range(n_bands + 1)]
    return list(zip(edges, edges[1:]))


_BANDS = _band_slices(len(_USABLE_BINS), _N_BANDS)


def _median(values: List[float]) -> float:
    s = sorted(values)
    mid = len(s) // 2
    return s[mid] if len(s) % 2 else (s[mid - 1] + s[mid]) / 2.0


def _band_levels(amps: bytes) -> Optional[List[float]]:
    """Per-sub-band level of one frame, in dB relative to the frame's mean."""
    usable = [amps[i] for i in _USABLE_BINS]
    mean = sum(usable) / len(usable)
    if mean < 1.0:
        return None  # empty or corrupt frame
    out = []
    for lo, hi in _BANDS:
        band = sum(usable[lo:hi]) / (hi - lo)
        out.append(20.0 * math.log10(max(band, 0.25) / mean))
    return out


def load_wifi_env(path: str) -> Tuple[Optional[str], Optional[str]]:
    """Read (ssid, password) from a KEY=VALUE file such as `.env`. Accepts
    `ssid` / `password`, optionally prefixed `WIFI_`, in any letter case."""
    found = {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            for raw in fh:
                line = raw.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                key = key.strip().lower()
                if key.startswith("export "):
                    key = key[7:].strip()
                if key.startswith("wifi_"):
                    key = key[5:]
                value = value.strip()
                if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
                    value = value[1:-1]
                found[key] = value
    except OSError:
        return None, None
    return found.get("ssid") or None, found.get("password") or None


def find_port() -> Optional[str]:
    for pattern in _PORT_GLOBS:
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[0]
    return None


class Esp32CsiBackend(CaptureBackend):
    name = "esp32"
    description = "ESP32 CSI over USB serial"
    quantity = "csi"
    # Per-link DSP settings. They drive the per-sub-band bars, and the room
    # energy too when the firmware is too old to report motion itself. CSI is
    # far finer than RSSI, so the RSSI defaults read any occupied room as
    # ACTIVE and trail real movement by seconds. Set from a recorded still /
    # sitting / walking session:
    #  * a fast baseline (about 2 s instead of 20 s). When someone moves and
    #    then stops, the spectrum settles into a new shape; a slow baseline
    #    keeps reporting that offset as motion long after they are still.
    #  * a fixed energy scale in dB, so sitting and walking do not both
    #    saturate.
    #  * a short window (1.6 s instead of 6.4 s) and no despiking, which
    #    otherwise swallows the onset of motion; each value is already a
    #    median over the tick's frames.
    link_params = {"baseline_alpha": 0.2, "energy_scale": 3.0,
                   "motion_window": 4, "hampel_window": 0}

    def __init__(self, port: Optional[str] = None, ssid: Optional[str] = None,
                 password: Optional[str] = None,
                 lock_timeout: Optional[float] = None):
        self.port = port
        self.ssid = ssid
        self.password = password if ssid else None
        # Joining means associating and waiting for DHCP: allow more time.
        self.lock_timeout = lock_timeout or (30.0 if self.password else 12.0)
        self._fd: Optional[int] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frames: List[Tuple[int, List[float]]] = []  # (rssi, band levels)
        self._locked = threading.Event()
        self._ap_ssid = ""
        self._ap_channel = 0
        self._rssi_smooth: Optional[float] = None
        self._motion: Optional[float] = None   # firmware's motion level, 0..1
        self._motion_t = 0.0
        self.error = ""

    # ---- serial plumbing ----------------------------------------------
    def _open(self) -> bool:
        if termios is None:
            self.error = "serial capture needs a POSIX system"
            return False
        port = self.port or find_port()
        if not port:
            self.error = "no USB serial device found"
            return False
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0          # raw in, raw out, no echo
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)
        except (OSError, termios.error) as e:
            self.error = f"cannot open {port}: {e}"
            return False
        self.port = port
        self._fd = fd
        return True

    def _send(self, line: str) -> None:
        if self._fd is not None:
            try:
                os.write(self._fd, line.encode("utf-8") + b"\n")
            except OSError:
                pass

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([self._fd], [], [], 0.25)
                if not ready:
                    continue
                chunk = os.read(self._fd, 8192)
            except (OSError, ValueError):
                return  # unplugged or closed
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                self._handle_line(raw.decode("ascii", "replace").strip())
            if len(buf) > 4096:   # not our firmware: never a newline
                buf = b""

    def _handle_line(self, line: str) -> None:
        if line.startswith("RS,CSI,"):
            parts = line.split(",")
            if len(parts) != 4 or len(parts[3]) != 128:
                return
            try:
                rssi = int(parts[2])
                levels = _band_levels(bytes.fromhex(parts[3]))
            except ValueError:
                return
            if levels is None:
                return
            with self._lock:
                self._frames.append((rssi, levels))
                if len(self._frames) > 400:     # nobody is reading: keep recent
                    del self._frames[:200]
            self._locked.set()
        elif line.startswith("RS,MOTION,"):
            try:
                self._motion = int(line[10:]) / 100.0
                self._motion_t = time.time()
            except ValueError:
                pass
        elif line.startswith("RS,LOCK,"):
            # RS,LOCK,<channel>,<rssi>,<bssid>,<ssid>  (ssid may contain commas)
            parts = line.split(",", 5)
            if len(parts) == 6:
                try:
                    self._ap_channel = int(parts[2])
                except ValueError:
                    self._ap_channel = 0
                self._ap_ssid = parts[5]
                with self._lock:
                    self._frames.clear()
                self._locked.set()
        elif line.startswith("RS,INFO,"):
            self.error = line[8:]

    # ---- backend protocol ---------------------------------------------
    def available(self) -> bool:
        if not self._open():
            return False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        if self.password:
            # Join the network. Hex keeps commas and spaces in either field safe.
            self._send("J,%s,%s" % (self.ssid.encode("utf-8").hex(),
                                    self.password.encode("utf-8").hex()))
        else:
            # Listen to a specific network, or to whatever it is locked onto.
            self._send(f"T,{self.ssid}" if self.ssid else "?")
        if not self._locked.wait(self.lock_timeout):
            if not self.error:
                self.error = (f"no RavenScope CSI firmware answered on "
                              f"{self.port} (see firmware/esp32-csi)")
            self.close()
            return False
        self.error = ""
        where = self._ap_ssid or "access point"
        chan = f" ch {self._ap_channel}" if self._ap_channel else ""
        self.description = (f"ESP32 CSI — {where}{chan}, "
                            f"{len(_USABLE_BINS)} subcarriers")
        return True

    def read(self) -> Optional[Sample]:
        with self._lock:
            frames, self._frames = self._frames, []
        if not frames:
            return None
        rssi = sum(f[0] for f in frames) / len(frames)
        if self._rssi_smooth is None:
            self._rssi_smooth = rssi
        else:
            self._rssi_smooth += 0.05 * (rssi - self._rssi_smooth)

        s = Sample(ts=time.time(), primary=_RSSI_KEY, unit="dB")
        # Use the firmware's own motion level when it is fresh; older firmware
        # sends none, and the engine then falls back to fusing the links.
        if self._motion is not None and s.ts - self._motion_t < 1.0:
            s.energy = self._motion
        label = self._ap_ssid or "ESP32"
        s.links[_RSSI_KEY] = rssi
        s.ssids[_RSSI_KEY] = f"{label} · total"
        for b in range(_N_BANDS):
            key = f"csi-band-{b + 1}"
            # Median across the tick's frames shrugs off the odd outlier frame.
            s.links[key] = self._rssi_smooth + _median([f[1][b] for f in frames])
            s.ssids[key] = f"{label} · band {b + 1}"
        return s

    def close(self) -> None:
        self._stop.set()
        fd, self._fd = self._fd, None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
