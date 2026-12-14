"""macOS WiFi RSSI capture.

Apple has made this genuinely annoying over the years:
  * the classic `airport -I` private binary was removed in recent macOS;
  * `wdutil info` reports RSSI but requires sudo;
  * `system_profiler SPAirPortDataType` works with NO sudo but is slow: ~1s on
    older releases, 10s+ on recent ones, which is useless for live sensing.

So where `airport` is gone we read the CoreWLAN framework directly through
`ctypes` (still stdlib only). That is what the Wi-Fi menu itself uses: it
returns the connected AP's RSSI in a few milliseconds, with no sudo and no
subprocess. `system_profiler` remains as a last-resort fallback.

On top of that, modern macOS (Sonoma+) *redacts the network name (SSID)* from
these tools unless the calling process has Location Services permission. The
RSSI still comes through — so sensing works fine — but the name may be blank.
We try an extra `networksetup -getairportnetwork` read to recover the name when
possible, and otherwise leave it empty so the UI can fall back to the BSSID.

The no-sudo `system_profiler` path also parses the *Other Local Wi-Fi Networks*
block, so RavenScope gets several illuminators on macOS without sudo — not just
the connected AP. Note that macOS only refreshes that neighbor scan every
~30-60s, so neighbor links update slowly and contribute less to live motion
than the connected AP, whose RSSI is read fresh on every call.
"""

from __future__ import annotations

import os
import re
import subprocess
import time
from typing import List, Optional, Tuple

from .base import CaptureBackend, Sample

_AIRPORT = ("/System/Library/PrivateFrameworks/Apple80211.framework/"
            "Versions/Current/Resources/airport")

_PROP_SIG = re.compile(r"Signal\s*/\s*Noise:\s*(-?\d+)\s*dBm")
# a "header" line is indented, ends with a colon, and has no value after it
_HEADER = re.compile(r"^(\s+)([^:]+?):\s*$")


def _run(cmd, timeout=6.0) -> str:
    try:
        out = subprocess.run(cmd, capture_output=True, text=True,
                             timeout=timeout)
        return out.stdout or ""
    except Exception:
        return ""


def _looks_redacted(name: Optional[str]) -> bool:
    if not name:
        return True
    low = name.strip().lower()
    return (low in ("", "<redacted>", "redacted")
            or "not associated" in low
            or "you are not" in low
            or low.startswith("wi-fi power"))


def _section_body(txt: str, label: str) -> str:
    """Return the indented body beneath a `label:` line, stopping at the first
    line that dedents back to (or past) the label's own indentation."""
    lines = txt.splitlines()
    for i, ln in enumerate(lines):
        if ln.strip().rstrip(":") == label.rstrip(":") and ln.strip().endswith(":"):
            indent = len(ln) - len(ln.lstrip())
            body = []
            for l2 in lines[i + 1:]:
                if l2.strip() and (len(l2) - len(l2.lstrip())) <= indent:
                    break
                body.append(l2)
            return "\n".join(body)
    return ""


def _networks_in(section: str) -> List[Tuple[str, float]]:
    """Parse (network_name, rssi) pairs from a section body. Each network is a
    bare `Name:` header followed by indented props incl. `Signal / Noise`."""
    out: List[Tuple[str, float]] = []
    cur_name: Optional[str] = None
    for ln in section.splitlines():
        if not ln.strip():
            continue
        sig = _PROP_SIG.search(ln)
        if sig:
            if cur_name is not None:
                out.append((cur_name, float(sig.group(1))))
                cur_name = None
            continue
        head = _HEADER.match(ln)
        if head:
            cur_name = head.group(2).strip()
    return out


class _CoreWLAN:
    """Tiny ctypes bridge to Apple's CoreWLAN framework.

    Only plain Objective-C message sends that return objects, integers or C
    strings, so one `objc_msgSend` prototype per return type is enough."""

    _FRAMEWORK = "/System/Library/Frameworks/CoreWLAN.framework/CoreWLAN"

    def __init__(self):
        import ctypes
        import ctypes.util

        c = ctypes
        objc = c.CDLL(ctypes.util.find_library("objc") or "libobjc.dylib")
        c.CDLL(self._FRAMEWORK)
        objc.objc_getClass.restype = c.c_void_p
        objc.objc_getClass.argtypes = [c.c_char_p]
        objc.sel_registerName.restype = c.c_void_p
        objc.sel_registerName.argtypes = [c.c_char_p]
        objc.objc_autoreleasePoolPush.restype = c.c_void_p
        objc.objc_autoreleasePoolPop.argtypes = [c.c_void_p]
        self._objc = objc

        def proto(restype, *argtypes):
            return c.CFUNCTYPE(restype, c.c_void_p, c.c_void_p, *argtypes)(
                ("objc_msgSend", objc))

        self._send_obj = proto(c.c_void_p)
        self._send_int = proto(c.c_long)
        self._send_cstr = proto(c.c_char_p)
        self._send_obj_cstr = proto(c.c_void_p, c.c_char_p)
        self._send_obj_obj = proto(c.c_void_p, c.c_void_p)
        self._send_obj_idx = proto(c.c_void_p, c.c_ulong)
        self._sels = {}
        self._client_cls = objc.objc_getClass(b"CWWiFiClient")
        self._nsstring_cls = objc.objc_getClass(b"NSString")
        if not self._client_cls or not self._nsstring_cls:
            raise RuntimeError("CoreWLAN unavailable")

    def _sel(self, name: str):
        sel = self._sels.get(name)
        if sel is None:
            sel = self._sels[name] = self._objc.sel_registerName(name.encode())
        return sel

    def _str(self, obj, selector: str) -> Optional[str]:
        """Read an NSString property; None when unset or redacted."""
        ns = self._send_obj(obj, self._sel(selector))
        if not ns:
            return None
        raw = self._send_cstr(ns, self._sel("UTF8String"))
        return raw.decode("utf-8", "replace") if raw else None

    def _interface(self, iface: Optional[str]):
        client = self._send_obj(self._client_cls, self._sel("sharedWiFiClient"))
        if not client:
            return None
        if iface:
            name = self._send_obj_cstr(
                self._nsstring_cls, self._sel("stringWithUTF8String:"),
                iface.encode())
            return self._send_obj_obj(
                client, self._sel("interfaceWithName:"), name)
        return self._send_obj(client, self._sel("interface"))

    def has_interface(self, iface: Optional[str] = None) -> bool:
        pool = self._objc.objc_autoreleasePoolPush()
        try:
            return bool(self._interface(iface))
        finally:
            self._objc.objc_autoreleasePoolPop(pool)

    def read(self, iface: Optional[str] = None):
        """Return (rssi, ssid, bssid) for the connected AP, or None when the
        radio is off or not associated. macOS only reveals the ssid/bssid to
        processes with Location Services permission."""
        pool = self._objc.objc_autoreleasePoolPush()
        try:
            wifi = self._interface(iface)
            if not wifi:
                return None
            rssi = self._send_int(wifi, self._sel("rssiValue"))
            if rssi == 0:  # CoreWLAN reports 0 when there is no link
                return None
            return (float(rssi), self._str(wifi, "ssid"),
                    self._str(wifi, "bssid"))
        finally:
            self._objc.objc_autoreleasePoolPop(pool)

    def neighbors(self, iface: Optional[str] = None):
        """Return [(ssid, bssid, rssi)] from the system's last scan. Networks
        macOS will not identify (no Location permission) are left out: with no
        stable name they cannot be tracked from one sample to the next."""
        pool = self._objc.objc_autoreleasePoolPush()
        try:
            wifi = self._interface(iface)
            if not wifi:
                return []
            neighbors = []
            cached = self._send_obj(wifi, self._sel("cachedScanResults"))
            nets = self._send_obj(cached, self._sel("allObjects")) if cached else None
            count = self._send_int(nets, self._sel("count")) if nets else 0
            for i in range(count):
                net = self._send_obj_idx(nets, self._sel("objectAtIndex:"), i)
                n_ssid = self._str(net, "ssid")
                n_bssid = self._str(net, "bssid")
                if n_ssid or n_bssid:
                    neighbors.append((n_ssid, n_bssid, float(
                        self._send_int(net, self._sel("rssiValue")))))
            return neighbors
        finally:
            self._objc.objc_autoreleasePoolPop(pool)


class MacOSBackend(CaptureBackend):
    name = "macos"
    description = "macOS RSSI"
    quantity = "rssi"

    def __init__(self, iface: Optional[str] = None, allow_sudo: bool = False):
        self.iface = iface
        self.allow_sudo = allow_sudo
        self._mode = None  # "airport" | "corewlan" | "wdutil" | "sysprofiler"
        self._corewlan = None
        self._neighbors = []
        self._neighbors_t = 0.0
        self._iface_cached = None
        self._ssid_cache = None
        self._ssid_cache_t = 0.0

    # ---- interface + SSID helpers -------------------------------------
    def _wifi_iface(self) -> str:
        if self.iface:
            return self.iface
        if self._iface_cached:
            return self._iface_cached
        dev = "en0"
        txt = _run(["networksetup", "-listallhardwareports"])
        m = re.search(r"Hardware Port:\s*Wi-?Fi\s*\nDevice:\s*(\w+)", txt)
        if m:
            dev = m.group(1)
        self._iface_cached = dev
        return dev

    def _ssid_via_networksetup(self) -> Optional[str]:
        now = time.time()
        if self._ssid_cache is not None and now - self._ssid_cache_t < 5.0:
            return self._ssid_cache or None
        txt = _run(["networksetup", "-getairportnetwork", self._wifi_iface()])
        m = re.search(r"Current Wi-?Fi Network:\s*(.+)", txt)
        name = m.group(1).strip() if m else None
        if _looks_redacted(name):
            name = None
        self._ssid_cache = name or ""
        self._ssid_cache_t = now
        return name

    def _name_for(self, found: Optional[str]) -> Optional[str]:
        if not _looks_redacted(found):
            return found
        return self._ssid_via_networksetup()

    # ---- backend protocol ---------------------------------------------
    def available(self) -> bool:
        if os.path.exists(_AIRPORT):
            self._mode = "airport"
            self.description = "macOS airport RSSI (fast)"
            return True
        try:
            corewlan = _CoreWLAN()
            if corewlan.has_interface(self.iface):
                self._corewlan = corewlan
                self._mode = "corewlan"
                self.description = "macOS CoreWLAN RSSI (fast, no sudo)"
                return True
        except Exception:
            pass  # framework missing or unloadable: use the slower tools
        if self.allow_sudo:
            self._mode = "wdutil"
            self.description = "macOS wdutil RSSI (sudo)"
            return True
        self._mode = "sysprofiler"
        self.description = "macOS system_profiler RSSI (slow, no sudo)"
        return True

    def read(self) -> Optional[Sample]:
        if self._mode == "airport":
            return self._read_airport()
        if self._mode == "corewlan":
            return self._read_corewlan()
        if self._mode == "wdutil":
            return self._read_wdutil()
        return self._read_sysprofiler()

    def _read_airport(self) -> Optional[Sample]:
        txt = _run([_AIRPORT, "-I"])
        m = re.search(r"agrCtlRSSI:\s*(-?\d+)", txt)
        b = re.search(r"BSSID:\s*([0-9a-fA-F:]+)", txt)
        ssid = re.search(r"\bSSID:\s*(.+)", txt)
        if not m:
            return None
        bssid = b.group(1) if b else "connected"
        s = Sample(ts=time.time(), primary=bssid, unit="dBm")
        s.links[bssid] = float(m.group(1))
        name = self._name_for(ssid.group(1).strip() if ssid else None)
        if name:
            s.ssids[bssid] = name
        return s

    def _read_corewlan(self) -> Optional[Sample]:
        got = self._corewlan.read(self.iface)
        if got is None:
            return None
        rssi, ssid, bssid = got
        key = bssid or ssid or "connected"
        s = Sample(ts=time.time(), primary=key, unit="dBm")
        s.links[key] = rssi
        if ssid:
            s.ssids[key] = ssid
        # Neighbours come from the system's periodic scan, which only changes
        # every ~30-60s, so re-reading that list on every sample buys nothing;
        # the connected AP above is the live link.
        if s.ts - self._neighbors_t >= 10.0:
            self._neighbors = self._corewlan.neighbors(self.iface)
            self._neighbors_t = s.ts
        for n_ssid, n_bssid, n_rssi in self._neighbors:
            n_key = n_bssid or n_ssid
            if n_key == key or n_rssi == 0:
                continue
            if n_key not in s.links or n_rssi > s.links[n_key]:
                s.links[n_key] = n_rssi
                if n_ssid:
                    s.ssids[n_key] = n_ssid
        return s

    def _read_wdutil(self) -> Optional[Sample]:
        txt = _run(["sudo", "-n", "wdutil", "info"])
        m = re.search(r"RSSI\s*:\s*(-?\d+)", txt)
        b = re.search(r"BSSID\s*:\s*([0-9a-fA-F:]+)", txt)
        ssid = re.search(r"\bSSID\s*:\s*(.+)", txt)
        if not m:
            return self._read_sysprofiler()
        bssid = b.group(1) if b else "connected"
        s = Sample(ts=time.time(), primary=bssid, unit="dBm")
        s.links[bssid] = float(m.group(1))
        name = self._name_for(ssid.group(1).strip() if ssid else None)
        if name:
            s.ssids[bssid] = name
        return s

    def _read_sysprofiler(self) -> Optional[Sample]:
        txt = _run(["system_profiler", "SPAirPortDataType"], timeout=25.0)
        s = Sample(ts=time.time(), unit="dBm")

        # --- connected AP (read fresh each call; this is the live link) ---
        cur = _networks_in(_section_body(txt, "Current Network Information"))
        if cur:
            raw, rssi = cur[0]
            resolved = self._name_for(None if _looks_redacted(raw) else raw)
            key = resolved or (raw if not _looks_redacted(raw) else "connected")
            s.primary = key
            s.links[key] = rssi
            if resolved:
                s.ssids[key] = resolved

        # --- neighbors from the last scan (slow refresh; extra illuminators)
        for raw, rssi in _networks_in(_section_body(txt, "Other Local Wi-Fi Networks")):
            if _looks_redacted(raw):
                continue  # no stable identifier — skip rather than add noise
            if raw in s.links:
                continue
            s.links[raw] = rssi
            s.ssids[raw] = raw

        return s if s.links else None
