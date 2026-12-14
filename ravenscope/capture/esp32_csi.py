"""ESP32 CSI capture over USB serial or Wi-Fi.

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

By default the password is sent to the board over the USB cable each time
RavenScope starts and is held in the board's RAM only: it is never written to
its flash.

Untethered use is opt-in (`save=True`, `--esp32-save` on the command line): the
board then stores the network name, the password and a random 16-byte key in
its flash, joins by itself at power-up, and needs USB only for power. RavenScope
keeps the same key in a private file and finds the board with a UDP broadcast.
The board streams only to a host that proves it holds the key (an HMAC over a
rising counter and the host's own address); the stream itself is the same
plain-text lines as on USB, neither encrypted nor signed.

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
import hashlib
import hmac
import math
import os
import select
import socket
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

_UDP_PORT = 8732                 # the board listens here for subscribe requests
_KEY_BYTES = 16
_HELLO_PERIOD = 1.0              # the board drops a subscriber after 5 s
_SILENCE = 3.0                   # no data this long: look for the board again
DEFAULT_KEY_PATH = os.path.join("~", ".ravenscope", "esp32.key")


def load_key(path: str) -> Optional[bytes]:
    """The key shared with the board, or None if there is no usable one."""
    try:
        with open(os.path.expanduser(path), "r", encoding="ascii") as fh:
            key = bytes.fromhex(fh.read().strip())
    except (OSError, ValueError):
        return None
    return key if len(key) == _KEY_BYTES else None


def save_key(path: str, key: bytes) -> None:
    """Write the key so only this user can read it."""
    path = os.path.expanduser(path)
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, mode=0o700, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="ascii") as fh:
        fh.write(key.hex() + "\n")
    os.chmod(path, 0o600)


def _local_ip_towards(address: str) -> str:
    """This machine's own address on the route to `address`. No packet is sent."""
    if address == "255.255.255.255":
        address = "192.0.2.1"    # documentation range: resolves the default route
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect((address, _UDP_PORT))
        return probe.getsockname()[0]
    except OSError:
        return "0.0.0.0"
    finally:
        probe.close()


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
    description = "ESP32 CSI"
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
                 lock_timeout: Optional[float] = None,
                 wifi: Optional[str] = None, save: bool = False,
                 key_path: Optional[str] = None):
        """`wifi`: None tries USB first and the network second; a string means
        the network only, either "" to find the board by broadcast or its
        address. `save`: over USB, also store the network on the board so that
        it can run untethered afterwards."""
        self.port = port
        self.ssid = ssid
        self.password = password if ssid else None
        self.wifi = wifi
        self.save = save
        self.key_path = key_path or DEFAULT_KEY_PATH
        self.saved = False            # True once the board confirmed a save
        self.over_wifi = False
        # Joining means associating and waiting for DHCP: allow more time.
        self.lock_timeout = lock_timeout or (30.0 if self.password else 12.0)
        self._fd: Optional[int] = None
        self._sock: Optional[socket.socket] = None
        self._key: Optional[bytes] = None
        self._board: Optional[str] = None     # the board's address, once heard
        self._counter = 0
        self._saved_evt = threading.Event()
        self._forgot_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frames: List[Tuple[int, List[float]]] = []  # (rssi, band levels)
        self._locked = threading.Event()
        self._ap_ssid = ""
        self._ap_seen: List[str] = []          # [channel, bssid] last reported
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
                # Over Wi-Fi the board repeats its lock every second. Only a
                # different access point makes the frames in hand stale.
                seen = [parts[2], parts[4]]          # channel, access point address
                changed = parts[5] != self._ap_ssid or seen != self._ap_seen
                self._ap_seen = seen
                self._ap_ssid = parts[5]
                if changed:
                    with self._lock:
                        self._frames.clear()
                self._locked.set()
        elif line == "RS,INFO,network saved":
            self._saved_evt.set()
        elif line == "RS,INFO,network forgotten":
            self._forgot_evt.set()
        elif line.startswith("RS,INFO,"):
            self.error = line[8:]

    # ---- network plumbing ---------------------------------------------
    def _hello(self, target: str) -> bytes:
        """A subscribe request the board will accept from this machine only:
        the MAC covers a rising counter and our own address."""
        self._counter = max(self._counter + 1, int(time.time() * 1000))
        text = f"{self._counter}|{_local_ip_towards(target)}".encode("ascii")
        mac = hmac.new(self._key, text, hashlib.sha256).digest()[:8]
        return f"RS?,{self._counter},{mac.hex()}".encode("ascii")

    def _net_reader(self) -> None:
        sock = self._sock
        next_hello = 0.0
        last_heard = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_hello:
                next_hello = now + _HELLO_PERIOD
                targets = []
                if self._board:
                    targets.append(self._board)
                if not self._board or now - last_heard > _SILENCE:
                    # Not found yet, or gone quiet (rebooted, new address).
                    targets.append(self.wifi or "255.255.255.255")
                for target in dict.fromkeys(targets):
                    try:
                        sock.sendto(self._hello(target), (target, _UDP_PORT))
                    except OSError as e:
                        if not self._locked.is_set():
                            self.error = f"cannot reach the network: {e}"
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                return  # closed
            lines = [l.strip() for l in data.decode("ascii", "replace").split("\n")]
            lines = [l for l in lines if l.startswith("RS,")]
            if not lines:
                continue
            if self._board != addr[0]:
                if self._board and now - last_heard <= _SILENCE:
                    continue      # the board we know is still talking
                self._board = addr[0]
            last_heard = now
            for line in lines:
                self._handle_line(line)

    # ---- backend protocol ---------------------------------------------
    def available(self) -> bool:
        if self.wifi is not None:
            return self._available_wifi()
        if self._available_usb():
            return True
        if self.save or load_key(self.key_path) is None:
            return False
        # Nothing usable on USB, but a board was set up for untethered use.
        usb_error = self.error
        self._reset()
        if self._available_wifi():
            return True
        self.error = f"{usb_error}; over Wi-Fi: {self.error}"
        return False

    def _reset(self) -> None:
        self.close()
        self._stop = threading.Event()
        self._locked = threading.Event()
        self.error = ""

    def _describe(self) -> None:
        self.error = ""
        where = self._ap_ssid or "access point"
        chan = f" ch {self._ap_channel}" if self._ap_channel else ""
        link = "over Wi-Fi" if self.over_wifi else "on USB"
        self.description = (f"ESP32 CSI {link} — {where}{chan}, "
                            f"{len(_USABLE_BINS)} subcarriers")

    def _available_usb(self) -> bool:
        if self.save and not self.password:
            self.error = "saving the network on the board needs its name and password"
            return False
        if not self._open():
            return False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        new_key = os.urandom(_KEY_BYTES) if self.save else None
        if self.password:
            # Join the network. Hex keeps commas and spaces in either field safe.
            fields = [self.ssid.encode("utf-8").hex(),
                      self.password.encode("utf-8").hex()]
            if new_key:
                self._send("P," + ",".join(fields + [new_key.hex()]))
            else:
                self._send("J," + ",".join(fields))
        else:
            # Listen to a specific network, or to whatever it is locked onto.
            self._send(f"T,{self.ssid}" if self.ssid else "?")
        if not self._locked.wait(self.lock_timeout):
            if not self.error:
                self.error = (f"no RavenScope CSI firmware answered on "
                              f"{self.port} (see firmware/esp32-csi)")
            self.close()
            return False
        if new_key:
            # Keep the key only once the board confirms it stored the same one.
            if not self._saved_evt.wait(3.0):
                self.error = ("the board did not confirm saving the network "
                              "(firmware too old? reflash firmware/esp32-csi)")
                self.close()
                return False
            save_key(self.key_path, new_key)
            self.saved = True
        self._describe()
        return True

    def _available_wifi(self) -> bool:
        self._key = load_key(self.key_path)
        if self._key is None:
            self.error = (f"no board key at {self.key_path}: connect the board "
                          f"by USB once and run with --esp32-save")
            return False
        if self.wifi:
            try:
                self.wifi = socket.gethostbyname(self.wifi)
            except OSError as e:
                self.error = f"cannot resolve {self.wifi}: {e}"
                return False
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.bind(("", 0))
            sock.settimeout(0.25)
        except OSError as e:
            self.error = f"cannot open a network socket: {e}"
            return False
        self._sock = sock
        self.over_wifi = True
        self._thread = threading.Thread(target=self._net_reader, daemon=True)
        self._thread.start()
        if not self._locked.wait(min(self.lock_timeout, 12.0)):
            if not self.error:
                self.error = ("no board answered on the network (is it powered, "
                              "and on the same network as this computer?)")
            self.close()
            self.over_wifi = False
            return False
        self._describe()
        return True

    def forget(self) -> bool:
        """Erase the saved network and key from a board on USB, and delete the
        local copy of the key."""
        if not self._open():
            return False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        done = False
        for _ in range(3):           # the board may still be starting up
            self._send("F")
            if self._forgot_evt.wait(2.0):
                done = True
                break
        self.close()
        if not done:
            self.error = f"the board on {self.port} did not confirm"
            return False
        try:
            os.remove(os.path.expanduser(self.key_path))
        except OSError:
            pass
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
        sock, self._sock = self._sock, None
        if sock is not None:
            sock.close()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
