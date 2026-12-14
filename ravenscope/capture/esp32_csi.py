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

Several boards can feed one RavenScope: one on USB plus any number on the
network that share the key. Each reports a short id, its links are named after
it, and the room's motion energy is the highest any of them reports.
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
from typing import Dict, List, Optional, Tuple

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
_USB = "usb"                     # source name of the board on the serial port
_CHIP_NAMES = {"esp32": "ESP32", "esp32c6": "ESP32-C6"}

_UDP_PORT = 8732                 # the board listens here for subscribe requests
_KEY_BYTES = 16
_HELLO_PERIOD = 1.0              # the board drops a subscriber after 5 s
_SILENCE = 3.0                   # no data this long: look for the board again
_BROADCAST_PERIOD = 5.0          # how often to look for boards not yet known
_RESEND_PERIOD = 6.0             # USB: repeat the command if the board missed it
_ID_GRACE = 2.0                  # wait this long for a board to say who it is
_MIN_RATE = 8.0                  # frames/s below which a board's data is too
                                 # sparse to trust (a healthy link gives ~24)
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


class _Board:
    """One sensor board and what it has sent, however it is reached."""

    def __init__(self, source: str):
        self.source = source             # _USB, or the board's network address
        self.ident = ""                  # short id the board reports
        self.chip = ""
        self.mode = ""                   # "join" or "passive"; "" = old firmware
        self.frames: List[Tuple[int, List[float]]] = []   # (rssi, band levels)
        self.first_frame_t = 0.0
        self.last_heard = 0.0            # time.monotonic()
        self.locked = False
        self.motion: Optional[float] = None    # the board's motion level, 0..1
        self.motion_t = 0.0
        self.ap_ssid = ""
        self.ap_channel = 0
        self.ap_seen: List[str] = []     # [channel, access point address]
        self.rssi_smooth: Optional[float] = None
        self.rate = 0.0                  # frames per second, smoothed

    @property
    def key(self) -> str:
        """Stable across a move from USB to Wi-Fi once the board has an id."""
        return self.ident or (self.source if self.source == _USB
                              else "net-" + self.source)

    @property
    def name(self) -> str:
        if not self.ident:
            return self.ap_ssid or "ESP32"
        return f"{_CHIP_NAMES.get(self.chip, self.chip or 'ESP32')} {self.ident}"

    @property
    def link(self) -> str:
        return "on USB" if self.source == _USB else "over Wi-Fi"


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
        """`wifi`: None uses a board on USB and any boards on the network
        together; a string means the network only, either "" to find boards by
        broadcast or one board's address. `save`: also store the network on the
        USB board so that it can run untethered afterwards."""
        self.port = port
        self.ssid = ssid
        self.password = password if ssid else None
        self.wifi = wifi
        self.save = save
        self.key_path = key_path or DEFAULT_KEY_PATH
        self.saved = False            # True once the board confirmed a save
        # Joining means associating and waiting for DHCP: allow more time.
        self.lock_timeout = lock_timeout or (30.0 if self.password else 12.0)
        self._fd: Optional[int] = None
        self._sock: Optional[socket.socket] = None
        self._key: Optional[bytes] = None
        self._counter = 0
        self._threads: List[threading.Thread] = []
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._boards: Dict[str, _Board] = {}       # by source
        self._locked = threading.Event()           # some board is sensing
        self._saved_evt = threading.Event()
        self._forgot_evt = threading.Event()
        self._last_read = 0.0
        self.error = ""

    # ---- what the boards send -----------------------------------------
    def _board(self, source: str) -> _Board:
        with self._lock:
            board = self._boards.get(source)
            if board is None:
                board = self._boards[source] = _Board(source)
            return board

    def _handle_line(self, source: str, line: str) -> None:
        board = self._board(source)
        board.last_heard = time.monotonic()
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
                if not board.frames and not board.first_frame_t:
                    board.first_frame_t = time.time()
                board.frames.append((rssi, levels))
                if len(board.frames) > 400:     # nobody is reading: keep recent
                    del board.frames[:200]
        elif line.startswith("RS,MOTION,"):
            try:
                board.motion = int(line[10:]) / 100.0
                board.motion_t = time.time()
            except ValueError:
                pass
        elif line.startswith("RS,LOCK,"):
            # RS,LOCK,<channel>,<rssi>,<bssid>,<ssid>  (ssid may contain commas)
            parts = line.split(",", 5)
            if len(parts) == 6:
                try:
                    board.ap_channel = int(parts[2])
                except ValueError:
                    board.ap_channel = 0
                # Over Wi-Fi the board repeats its lock every second. Only a
                # different access point makes the frames in hand stale.
                seen = [parts[2], parts[4]]          # channel, access point address
                changed = parts[5] != board.ap_ssid or seen != board.ap_seen
                board.ap_seen = seen
                board.ap_ssid = parts[5]
                if changed:
                    with self._lock:
                        board.frames.clear()
                # A board left to itself locks passively onto the strongest
                # access point. When we asked it to join, that is not yet the
                # lock we are waiting for: the command has not landed.
                wanted = True
                if source == _USB and self.password:
                    wanted = (board.mode == "join" or
                              (not board.mode and board.ap_ssid == self.ssid))
                board.locked = wanted
                if wanted:
                    self._locked.set()
        elif line.startswith("RS,ID,"):
            parts = line.split(",")
            if len(parts) >= 3 and parts[2]:
                board.ident = parts[2]
                board.chip = parts[3] if len(parts) > 3 else ""
                board.mode = parts[4] if len(parts) > 4 else ""
        elif line == "RS,INFO,network saved":
            self._saved_evt.set()
        elif line == "RS,INFO,network forgotten":
            self._forgot_evt.set()
        elif line.startswith("RS,INFO,"):
            self.error = line[8:]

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

    def _start(self, target) -> None:
        thread = threading.Thread(target=target, daemon=True)
        self._threads.append(thread)
        thread.start()

    def _usb_reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([self._fd], [], [], 0.25)
                if not ready:
                    continue
                chunk = os.read(self._fd, 8192)
            except (OSError, ValueError, TypeError):
                return  # unplugged or closed
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("RS,"):
                    self._handle_line(_USB, line)
            if len(buf) > 4096:   # not our firmware: never a newline
                buf = b""

    # ---- network plumbing ---------------------------------------------
    def _hello(self, target: str) -> bytes:
        """A subscribe request a board will accept from this machine only:
        the MAC covers a rising counter and our own address."""
        self._counter = max(self._counter + 1, int(time.time() * 1000))
        text = f"{self._counter}|{_local_ip_towards(target)}".encode("ascii")
        mac = hmac.new(self._key, text, hashlib.sha256).digest()[:8]
        return f"RS?,{self._counter},{mac.hex()}".encode("ascii")

    def _net_reader(self) -> None:
        sock = self._sock
        next_hello = 0.0
        next_search = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_hello:
                next_hello = now + _HELLO_PERIOD
                with self._lock:
                    known = [b for b in self._boards.values() if b.source != _USB]
                targets = [b.source for b in known if now - b.last_heard <= _SILENCE]
                # Look for boards not heard from: none yet, one gone quiet
                # (rebooted, new address), or newly powered up.
                if len(targets) < len(known) or not known or now >= next_search:
                    next_search = now + _BROADCAST_PERIOD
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
            for raw in data.decode("ascii", "replace").split("\n"):
                line = raw.strip()
                if line.startswith("RS,"):
                    self._handle_line(addr[0], line)

    def _start_net(self) -> bool:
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
        self._start(self._net_reader)
        return True

    # ---- backend protocol ---------------------------------------------
    def _usb_command(self, new_key: Optional[bytes]) -> str:
        if self.password:
            # Join the network. Hex keeps commas and spaces in either field safe.
            fields = [self.ssid.encode("utf-8").hex(),
                      self.password.encode("utf-8").hex()]
            if new_key:
                return "P," + ",".join(fields + [new_key.hex()])
            return "J," + ",".join(fields)
        # Listen to a specific network, or to whatever it is locked onto.
        return f"T,{self.ssid}" if self.ssid else "?"

    def available(self) -> bool:
        self._key = load_key(self.key_path)
        if self.wifi is not None and self._key is None:
            self.error = (f"no board key at {self.key_path}: connect a board "
                          f"by USB once and run with --esp32-save")
            return False
        if self.save and not self.password:
            self.error = "saving the network on the board needs its name and password"
            return False

        usb = self.wifi is None and self._open()
        usb_error = "" if usb else self.error
        if self.save and not usb:
            return False
        command = None
        new_key = None
        if usb:
            self._start(self._usb_reader)
            if self.save:
                # Every board shares one key, so a second board must not
                # replace the one the first is already using.
                new_key = self._key or os.urandom(_KEY_BYTES)
            command = self._usb_command(new_key)
            self._send(command)
        # The network is used whenever a key says a board was set up for it.
        net = self._key is not None and self._start_net()
        if not usb and not net:
            self.error = self.error or usb_error
            return False

        # Wait for the first board, and for the USB board in any case: it has a
        # command to act on, and a network board may well answer before it.
        timeout = self.lock_timeout if usb else min(self.lock_timeout, 12.0)
        start = time.monotonic()
        sent = start
        while time.monotonic() - start < timeout:
            with self._lock:
                usb_board = self._boards.get(_USB)
            if self._locked.is_set() and (not usb or (usb_board and usb_board.locked)):
                break
            # The board may have been starting up when the command went out.
            # Firmware that reports its mode ignores a repeat while it joins;
            # older firmware starts the join over, so give that one time.
            period = 2.0 if usb_board and usb_board.mode else _RESEND_PERIOD
            if command and time.monotonic() - sent > period:
                self._send(command)
                sent = time.monotonic()
            time.sleep(0.25)
        if not self._locked.is_set():
            if not self.error:
                parts = []
                if self.wifi is None:
                    parts.append(usb_error or f"no RavenScope CSI firmware answered "
                                 f"on {self.port} (see firmware/esp32-csi)")
                if net:
                    parts.append("no board answered on the network (is it powered, "
                                 "and on the same network as this computer?)")
                self.error = "; ".join(parts)
            self.close()
            return False
        if self.save:
            # Keep the key only once the board confirms it stored the same one.
            if not self._saved_evt.wait(3.0):
                self.error = ("the board did not confirm saving the network "
                              "(firmware too old? reflash firmware/esp32-csi)")
                self.close()
                return False
            save_key(self.key_path, new_key)
            self.saved = True
        if net:
            # Give the other boards a moment to answer the first search.
            time.sleep(max(0.0, 2.0 - (time.monotonic() - start)))
        self.error = ""
        self.description = self._describe()
        return True

    def _active(self) -> List[_Board]:
        """Boards to report, in a stable order. A board reachable both ways
        counts once, on USB."""
        now = time.monotonic()
        with self._lock:
            boards = sorted(self._boards.values(), key=lambda b: b.key)
        on_usb = {b.ident for b in boards if b.source == _USB and b.ident
                  and now - b.last_heard <= _SILENCE}
        return [b for b in boards if b.locked
                and not (b.source != _USB and b.ident in on_usb)]

    def _describe(self) -> str:
        boards = self._active()
        first = boards[0]
        where = first.ap_ssid or "access point"
        chan = f" ch {first.ap_channel}" if first.ap_channel else ""
        tail = f"{where}{chan}, {len(_USABLE_BINS)} subcarriers"
        if len(boards) == 1:
            return f"ESP32 CSI {first.link} — {tail}"
        names = ", ".join(f"{b.name} {b.link}" for b in boards)
        return f"ESP32 CSI, {len(boards)} sensors ({names}) — {tail}"

    def read(self) -> Optional[Sample]:
        boards = self._active()
        now = time.time()
        elapsed = min(5.0, max(0.05, now - self._last_read)) if self._last_read else 0.4
        self._last_read = now
        taken = []
        for board in boards:
            with self._lock:
                frames, board.frames = board.frames, []
            board.rate += 0.3 * (len(frames) / elapsed - board.rate)
            taken.append((board, frames))
        # A board on a weak link delivers frames in fits and starts, and its
        # motion level then jumps for no reason. Leave it out while a healthy
        # board is reporting; alone, it is still better than nothing.
        if any(b.rate >= _MIN_RATE for b, _ in taken):
            taken = [(b, f) for b, f in taken if b.rate >= _MIN_RATE]
        s = Sample(ts=now, unit="dB")
        energies = []
        for board, frames in taken:
            if not frames:
                continue
            if not board.ident and now - board.first_frame_t < _ID_GRACE:
                continue    # its id names its links: wait for it
            rssi = sum(f[0] for f in frames) / len(frames)
            if board.rssi_smooth is None:
                board.rssi_smooth = rssi
            else:
                board.rssi_smooth += 0.05 * (rssi - board.rssi_smooth)
            total = f"csi-{board.key}-rssi"
            if not s.primary:
                s.primary = total
            s.links[total] = rssi
            s.ssids[total] = f"{board.name} · total"
            for b in range(_N_BANDS):
                key = f"csi-{board.key}-band-{b + 1}"
                # Median across the tick's frames shrugs off the odd outlier frame.
                s.links[key] = board.rssi_smooth + _median([f[1][b] for f in frames])
                s.ssids[key] = f"{board.name} · band {b + 1}"
            # The board's own motion level when it is fresh; older firmware
            # sends none.
            if board.motion is not None and now - board.motion_t < 1.0:
                energies.append(board.motion)
        if not s.links:
            return None
        # With every board reporting motion, the room is as active as the
        # busiest sensor. Otherwise the engine falls back to fusing the links.
        if energies and len(energies) * (_N_BANDS + 1) == len(s.links):
            s.energy = max(energies)
        return s

    def forget(self) -> bool:
        """Erase the saved network and key from the board on USB. The key file
        here stays: other boards may still be using it."""
        if not self._open():
            return False
        self._start(self._usb_reader)
        done = False
        for _ in range(3):           # the board may still be starting up
            self._send("F")
            if self._forgot_evt.wait(2.0):
                done = True
                break
        self.close()
        if not done:
            self.error = f"the board on {self.port} did not confirm"
        return done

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
        for thread in self._threads:
            if thread is not threading.current_thread():
                thread.join(timeout=1.0)
