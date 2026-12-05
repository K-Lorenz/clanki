"""WLAN-Verbindung zum Clanki-Hotspot lokal am Pi abfragen."""
import os
from pathlib import Path
import re
import subprocess
import sys
import threading


POLL_SECONDS = 2.0
QUERY_TIMEOUT = 1.0


def _output(command):
    try:
        result = subprocess.run(command, capture_output=True, timeout=QUERY_TIMEOUT,
                                env={**os.environ, "LC_ALL": "C"})
    except (OSError, subprocess.TimeoutExpired):
        return None
    return result.stdout if result.returncode == 0 else None


def _association(interface, ssid):
    output = _output(["iw", "dev", interface, "link"])
    if output is not None:
        if output.strip() == b"Not connected.":
            return False
        if output.startswith(b"Connected to "):
            if not ssid:
                return True
            match = re.search(rb"^\s*SSID: ([^\r\n]+)", output, re.MULTILINE)
            if match:
                # iw maskiert unter anderem Nicht-ASCII-Bytes hexadezimal.
                name = re.sub(rb"\\x([0-9a-fA-F]{2})",
                              lambda code: bytes.fromhex(code[1].decode("ascii")), match[1])
                return name == ssid.encode("utf-8")

    # Raspberry Pi OS mit NetworkManager, auch ohne das optionale Programm iw.
    # Nur die lokale AP-Liste lesen. Weder Scan noch Verbindungsaufbau anstoßen.
    output = _output(["nmcli", "--terse", "--escape", "no", "--fields", "ACTIVE,SSID",
                      "device", "wifi", "list", "ifname", interface, "--rescan", "no"])
    if output is not None:
        for line in output.splitlines():
            active, _, name = line.partition(b":")
            if active == b"yes":
                if ssid and not name:
                    return None
                return not ssid or name == ssid.encode("utf-8")
        # Eine leere AP-Liste ist auch bei einem unverwalteten Gerät möglich.
        state = _output(["nmcli", "--get-values", "GENERAL.STATE", "device", "show", interface])
        if state and state.partition(b" ")[0].strip() in (b"20", b"30"):  # unavailable, disconnected
            return False
    return None


def hotspot_connected(interface, ssid):
    """True bei Zuordnung zum Ziel-WLAN, False bei Trennung, None wenn unbekannt."""
    if sys.platform != "linux":
        return None
    try:
        state = (Path("/sys/class/net") / interface / "operstate").read_text().strip()
    except FileNotFoundError:
        # Auf dem Pi bedeutet auch ein fehlendes WLAN-Interface: kein Hotspot.
        try:
            model = Path("/proc/device-tree/model").read_bytes()
        except OSError:
            return None
        return False if b"Raspberry Pi" in model else None
    except OSError:
        state = None
    if state in ("down", "lowerlayerdown", "notpresent"):
        return False
    return _association(interface, ssid)


class HotspotMonitor:
    """Langsame Systemabfragen vom Regel- und Anzeigetakt entkoppeln."""

    def __init__(self):
        self.interface = os.getenv("CLANKI_WIFI_INTERFACE") or "wlan0"
        self.ssid = os.getenv("CLANKI_HOTSPOT_SSID") or None
        self.connected: bool | None = None
        self._stop = threading.Event()
        self._thread = None

    def _poll(self):
        while not self._stop.is_set():
            sample = hotspot_connected(self.interface, self.ssid)
            if sample is not None:
                self.connected = sample
            self._stop.wait(POLL_SECONDS)

    def start(self):
        if self._thread is None and sys.platform == "linux":
            self.connected = None
            self._stop.clear()
            self._thread = threading.Thread(target=self._poll, name="clanki-hotspot", daemon=True)
            self._thread.start()
        return self

    def stop(self):
        if self._thread is not None:
            self._stop.set()
            self._thread.join()
            self._thread = None

    __enter__ = start

    def __exit__(self, *_):
        self.stop()
