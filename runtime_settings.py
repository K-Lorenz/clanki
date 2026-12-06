"""Persist the last accepted preferences for a single Clanki service."""

import json
import logging
import os
import tempfile
import threading
from pathlib import Path

from robot import DETECTION_FPS_DEFAULT


FOLLOW_SPEED = 0.15
DEFAULT_FOLLOW = "white_cap"
FOLLOW_LIMITS = {"speed": (0.05, 0.30), "detection_fps": (2, 8), "search_angle": (0.0, 180.0),
                 "stop_distance": (0.6, 3.0), "distance_tolerance": (0.05, 0.50), "center_tolerance": (5, 60)}
FOLLOW_NAMES = {"person": "der Person", "red_hair": "der Person mit roten Haaren",
                "white_cap": "der Person mit weißer Kappe"}
FOLLOW_DEFAULTS = dict(speed=FOLLOW_SPEED, detection_fps=DETECTION_FPS_DEFAULT, search_angle=180.0,
                       stop_distance=1.5, distance_tolerance=0.20, center_tolerance=20, target=DEFAULT_FOLLOW,
                       drive_while_gripping=False)
VISION_MODES = ("auto", "on", "off")
LOG = logging.getLogger(__name__)


class SettingsWriteError(RuntimeError):
    pass


def follow_values(updates):
    """Validate before updating any live value and normalize numeric controls."""
    values = {}
    for key, value in updates.items():
        if key == "drive_while_gripping":
            if not isinstance(value, bool):
                raise ValueError("Fahren mit Werkzeug muss ein- oder ausgeschaltet sein.")
            values[key] = value
            continue
        if key == "target":
            if not isinstance(value, str) or value not in FOLLOW_NAMES:
                raise ValueError(f"Unbekanntes Ziel: {value}")
            values[key] = value
            continue
        if key not in FOLLOW_LIMITS:
            raise ValueError(f"Unbekannter Folgeregler: {key}")
        lo, hi = FOLLOW_LIMITS[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not lo <= value <= hi:
            raise ValueError(f"{key} muss eine Zahl von {lo} bis {hi} sein.")
        if key in ("detection_fps", "center_tolerance"):
            if int(value) != value:
                label = "Die Erkennungsrate" if key == "detection_fps" else "Die Toleranz um die Bildmitte"
                raise ValueError(f"{label} muss ganzzahlig zwischen {lo} und {hi} sein.")
            values[key] = int(value)
        else:
            values[key] = float(value)
    return values


def settings_path():
    override = os.environ.get("CLANKI_SETTINGS_FILE")
    if override:
        return Path(override).expanduser().resolve()
    config = Path(os.environ.get("XDG_CONFIG_HOME", ""))
    if not config.is_absolute():
        config = Path.home() / ".config"
    return config / "clanki" / "runtime-settings.json"


class RuntimeSettings:
    """Keep a shared snapshot, publishing it atomically after each accepted change."""

    def __init__(self, path):
        self.path = Path(path)
        self._lock = threading.Lock()
        self._record = self._load()

    def _load(self):
        try:
            with self.path.open(encoding="utf-8") as source:
                saved = json.load(source)
            if not isinstance(saved, dict):
                raise ValueError("Kein Einstellungsobjekt")
        except FileNotFoundError:
            saved = {}
        except (OSError, ValueError, RecursionError) as exc:
            LOG.warning("Clanki-Einstellungen konnten nicht gelesen werden: %s", exc)
            saved = {}

        follow = FOLLOW_DEFAULTS.copy()
        stored_follow = saved.get("follow", {})
        if isinstance(stored_follow, dict):
            for key, value in stored_follow.items():
                if key not in follow:
                    continue
                try:
                    follow.update(follow_values({key: value}))
                except ValueError:
                    LOG.warning("Ungültiger gespeicherter Folgeregler %s. Standardwert wird verwendet.", key)
        mode = saved.get("vision_mode", "auto")
        if mode not in VISION_MODES:
            LOG.warning("Ungültiger gespeicherter Modus für die Bilderkennung. Auto wird verwendet.")
            mode = "auto"
        return {"follow": follow, "vision_mode": mode}

    @property
    def follow(self):
        with self._lock:
            return self._record["follow"].copy()

    @property
    def vision_mode(self):
        with self._lock:
            return self._record["vision_mode"]

    def save_follow(self, values):
        values = follow_values(values)
        with self._lock:
            self._save({**self._record, "follow": {**self._record["follow"], **values}})

    def save_vision_mode(self, mode):
        if mode not in VISION_MODES:
            raise ValueError("Unbekannter Modus für die Bilderkennung.")
        with self._lock:
            self._save({**self._record, "vision_mode": mode})

    def _save(self, record):
        if record == self._record:
            return
        temp_path = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.path.parent,
                                             prefix=f".{self.path.name}.", delete=False) as target:
                temp_path = Path(target.name)
                json.dump(record, target, ensure_ascii=False, indent=2, allow_nan=False)
                target.flush()
                os.fsync(target.fileno())
            os.replace(temp_path, self.path)
        except OSError as exc:
            LOG.warning("Clanki-Einstellungen konnten nicht gespeichert werden: %s", exc)
            raise SettingsWriteError("Die Einstellungen konnten nicht gespeichert werden.") from exc
        finally:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except OSError as exc:
                    LOG.warning("Temporäre Einstellungsdatei konnte nicht entfernt werden: %s", exc)
        self._record = record
        if hasattr(os, "O_DIRECTORY"):
            try:
                parent = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(parent)
                finally:
                    os.close(parent)
            except OSError as exc:
                LOG.warning("Verzeichnis der Clanki-Einstellungen konnte nicht synchronisiert werden: %s", exc)
