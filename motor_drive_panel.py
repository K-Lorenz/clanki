"""German keyboard-driving controls for Clanki's Tk dashboard."""

import json
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
import tkinter as tk
from tkinter import ttk

from motor_bus import COUNTS_PER_TURN, DEFAULT_RPM, MAX_RPM, POSITION_MODE, ST3215
from motor_drive import (
    DRIVE_MODE_LABELS,
    DRIVE_ROLE_LABELS,
    DriveAssignment,
    DriveMode,
    DriveRole,
    DriveSetup,
    required_assignments,
)


_MODE_FOR_LABEL = {label: mode for mode, label in DRIVE_MODE_LABELS.items()}
_ROLE_FOR_LABEL = {label: role for role, label in DRIVE_ROLE_LABELS.items()}
_KEY_HELP = {
    DriveMode.DRIVE: "W / ↑ vorwärts · S / ↓ rückwärts · A / ← links · D / → rechts.",
    DriveMode.TURN: "A / ← nach links drehen · D / → nach rechts drehen.",
    DriveMode.STEER: "A / ← nach links lenken · D / → nach rechts lenken.",
}
_MOTOR_MODES = {0: "Winkelmodus", 1: "Drehzahlmodus", 2: "PWM-Modus", 3: "Umdrehungsmodus"}
_AXIS_KEYS = frozenset(("w", "up", "s", "down", "a", "left", "d", "right"))


def _format_angle(value):
    return f"{value:.3f}".rstrip("0").rstrip(".").replace(".", ",")


class _AssignmentRow:
    def __init__(self, parent, address):
        self.role = tk.StringVar(parent)
        self.reversed = tk.BooleanVar(parent)
        self.state = ttk.Label(parent, style="PanelMuted.TLabel")
        self.rotation = ttk.Label(parent, style="PanelMuted.TLabel")
        self.role_box = ttk.Combobox(
            parent, textvariable=self.role, values=("", *DRIVE_ROLE_LABELS.values()), width=21,
        )
        self.reverse_box = ttk.Checkbutton(parent, variable=self.reversed, style="Motor.TCheckbutton")
        self.widgets = (
            ttk.Label(parent, text=address[0], style="PanelMuted.TLabel"),
            ttk.Label(parent, text=str(address[1]), style="PanelMuted.TLabel"),
            self.state, self.rotation, self.role_box, self.reverse_box,
        )

    def show(self, index, motor, online):
        for column, widget in enumerate(self.widgets):
            widget.grid(row=index + 1, column=column, sticky="ew", padx=5, pady=3)
        state = "Offline"
        reading = "—"
        if online and motor is not None:
            state = _MOTOR_MODES.get(motor.mode, f"Modus {motor.mode}")
            if motor.status:
                state += f" · Fehler 0x{motor.status:02X}"
            if motor.mode == 0:
                reading = f"{_format_angle(motor.position * 360 / COUNTS_PER_TURN)}°"
            elif motor.mode == 1:
                reading = f"{motor.rpm:.1f} U/min".replace(".", ",")
        self.state.configure(text=state)
        self.rotation.configure(text=reading)

    def hide(self):
        for widget in self.widgets:
            widget.grid_remove()

    def lock(self, locked):
        self.role_box.configure(state="disabled" if locked else "readonly")
        self.reverse_box.configure(state="disabled" if locked else "normal")


class DrivePanel(ttk.Frame):
    """Configure motor roles, then send keyboard axes while the tab owns focus."""

    def __init__(self, parent, *, on_arm, on_disarm, on_axes, settings_path: Path | None = None):
        super().__init__(parent, style="Panel.TFrame", padding=(12, 12))
        self._window = self.winfo_toplevel()
        self._on_arm = on_arm
        self._on_disarm = on_disarm
        self._on_axes = on_axes
        self._settings_path = settings_path
        self._rows = {}
        self._motors = {}
        self._online = set()
        self._armed_addresses = set()
        self._visible = False
        self._armed = False
        self._armed_mode = DriveMode.DRIVE
        self._held = set()
        self._releases = {}
        self._axes = (0, 0)
        self._focus_job = None

        self.mode = tk.StringVar(self, DRIVE_MODE_LABELS[DriveMode.DRIVE])
        self.rpm = tk.StringVar(self, str(DEFAULT_RPM))
        self.steering_center = tk.StringVar(self)
        self.steering_left = tk.StringVar(self, "10")
        self.steering_right = tk.StringVar(self, "10")
        self._help = tk.StringVar(self)
        self._status = tk.StringVar(self, "Motoren zuordnen und die Fahrsteuerung freigeben.")
        self._build()
        self._load_settings()
        self._sync_controls()
        self._bindings = {
            "<KeyPress>": self._window.bind("<KeyPress>", self._key_press, add="+"),
            "<KeyRelease>": self._window.bind("<KeyRelease>", self._key_release, add="+"),
            "<FocusOut>": self._window.bind("<FocusOut>", self._focus_out, add="+"),
            "<Unmap>": self._window.bind("<Unmap>", self._unmap, add="+"),
        }

    def _build(self):
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)
        settings = ttk.Frame(self, style="Panel.TFrame")
        settings.grid(row=0, column=0, sticky="ew")
        settings.columnconfigure(4, weight=1)
        ttk.Label(settings, text="Fahrmodus", style="PanelMuted.TLabel").grid(row=0, column=0, sticky="w")
        self._mode_box = ttk.Combobox(
            settings, textvariable=self.mode, values=tuple(DRIVE_MODE_LABELS.values()), width=21,
        )
        self._mode_box.grid(row=0, column=1, padx=(6, 10), sticky="w")
        self._mode_box.bind("<<ComboboxSelected>>", lambda _: self._sync_controls())
        ttk.Label(settings, text="Soll U/min", style="PanelMuted.TLabel").grid(row=0, column=2, sticky="w")
        self._rpm_box = ttk.Entry(settings, textvariable=self.rpm, width=6)
        self._rpm_box.grid(row=0, column=3, padx=(6, 10), sticky="w")
        self._arm_button = ttk.Button(
            settings, text="Fahren freigeben", command=self._arm, style="Primary.TButton",
        )
        self._arm_button.grid(row=0, column=5, padx=(0, 8), sticky="e")
        self._stop_button = ttk.Button(settings, text="Stopp", command=self._stop, style="Stop.TButton")
        self._stop_button.grid(row=0, column=6, sticky="e")
        help_label = ttk.Label(self, textvariable=self._help, style="PanelMuted.TLabel", wraplength=550)
        help_label.grid(row=1, column=0, sticky="w", pady=(8, 10))

        motors = ttk.Frame(self, style="Motor.TFrame", padding=4)
        motors.grid(row=2, column=0, sticky="nsew")
        motors.columnconfigure(0, weight=1)
        motors.rowconfigure(0, weight=1)
        background = ttk.Style(self).lookup("Panel.TFrame", "background") or "#182337"
        self._motor_canvas = tk.Canvas(motors, height=184, background=background, highlightthickness=0)
        self._motor_canvas.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(motors, orient="vertical", command=self._motor_canvas.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self._motor_canvas.configure(yscrollcommand=scroll.set)
        self._motor_table = ttk.Frame(self._motor_canvas, style="Panel.TFrame")
        table_window = self._motor_canvas.create_window(0, 0, window=self._motor_table, anchor="nw")
        self._motor_canvas.bind("<Configure>", lambda event: self._motor_canvas.itemconfigure(
            table_window, width=event.width,
        ))
        self._motor_table.bind("<Configure>", lambda _: self._motor_canvas.configure(
            scrollregion=self._motor_canvas.bbox(table_window),
        ))
        headings = ("COM-Port", "Bus-ID", "Motorzustand", "Position / Drehzahl", "Aufgabe", "Umkehren")
        for column, heading in enumerate(headings):
            self._motor_table.columnconfigure(column, weight=int(column in (2, 3, 4)))
            ttk.Label(self._motor_table, text=heading, style="PanelMuted.TLabel").grid(
                row=0, column=column, sticky="w", padx=5, pady=(4, 6),
            )
        self._empty = ttk.Label(self._motor_table, text="Keine Motoren erkannt.", style="PanelMuted.TLabel")
        self._empty.grid(row=1, column=0, columnspan=6, sticky="w", padx=5, pady=7)

        calibration = ttk.Frame(self, style="Panel.TFrame")
        calibration.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        calibration.columnconfigure(5, weight=1)
        self._calibration_inputs = []
        for column, (label, variable) in enumerate((
            ("Lenkmitte (°)", self.steering_center),
            ("Weg links (°)", self.steering_left),
            ("Weg rechts (°)", self.steering_right),
        )):
            ttk.Label(calibration, text=label, style="PanelMuted.TLabel").grid(
                row=0, column=column, padx=(0, 7), sticky="w",
            )
            entry = ttk.Entry(calibration, textvariable=variable, width=7)
            entry.grid(row=1, column=column, padx=(0, 7), pady=(3, 0), sticky="w")
            self._calibration_inputs.append(entry)
        self._capture_button = ttk.Button(calibration, text="Istwinkel übernehmen", command=self._capture)
        self._capture_button.grid(row=1, column=3, sticky="w", padx=(0, 8))
        self._save_button = ttk.Button(calibration, text="Kalibrierung speichern", command=self._save_settings)
        self._save_button.grid(row=1, column=4, sticky="w")
        status_label = ttk.Label(self, textvariable=self._status, style="PanelMuted.TLabel", wraplength=550)
        status_label.grid(row=4, column=0, sticky="ew", pady=(10, 0))

        def resize_text(event):
            wraplength = max(160, event.width - 24)
            help_label.configure(wraplength=wraplength)
            status_label.configure(wraplength=wraplength)

        self.bind("<Configure>", resize_text)

    def _sync_controls(self):
        self._mode_box.configure(state="disabled" if self._armed else "readonly")
        for control in (self._rpm_box, self._capture_button, *self._calibration_inputs):
            control.configure(state="disabled" if self._armed else "normal")
        self._save_button.configure(state="disabled" if self._armed or self._settings_path is None else "normal")
        self._arm_button.configure(state="disabled" if self._armed else "normal")
        self._stop_button.configure(state="normal" if self._armed else "disabled")
        for row in self._rows.values():
            row.lock(self._armed)
        mode = _MODE_FOR_LABEL[self.mode.get()]
        self._help.set(f"{_KEY_HELP[mode]} Tasten gedrückt halten. Leertaste oder Esc stoppt.")

    def _assignments(self):
        return tuple(
            DriveAssignment(address, _ROLE_FOR_LABEL[row.role.get()], row.reversed.get())
            for address, row in self._rows.items() if row.role.get() in _ROLE_FOR_LABEL
        )

    def _read_setup(self, *, require_center=True):
        mode = _MODE_FOR_LABEL[self.mode.get()]
        assignments = self._assignments()
        steer = mode != DriveMode.TURN and any(item.role == DriveRole.STEERING for item in assignments)
        center = self.steering_center.get().strip()
        if require_center and steer and not center:
            raise ValueError("Lenkmitte eintragen oder den Istwinkel des Lenkservos übernehmen.")
        try:
            rpm = float(self.rpm.get().strip().replace(",", "."))
        except ValueError as error:
            raise ValueError("Für die Drehzahl eine Zahl eingeben.") from error
        if not isfinite(rpm) or not 0 < rpm <= MAX_RPM:
            raise ValueError(f"Drehzahl über 0 bis {MAX_RPM} U/min eingeben.")
        if require_center and not steer:
            return DriveSetup(mode, assignments, rpm, 0.0, 10.0, 10.0)
        try:
            left, right = (
                float(variable.get().strip().replace(",", "."))
                for variable in (self.steering_left, self.steering_right)
            )
            center_angle = float(center.replace(",", ".")) if center else 0.0
        except ValueError as error:
            raise ValueError("Für die Lenkwinkel Zahlen eingeben.") from error
        if not all(map(isfinite, (center_angle, left, right))) or not 0 <= center_angle <= 360 or min(left, right) <= 0:
            raise ValueError("Lenkmitte zwischen 0 und 360° und positive Ausschläge links und rechts eingeben.")
        return DriveSetup(mode, assignments, rpm, center_angle, left, right)

    def _has_keyboard_focus(self):
        try:
            focus = self._window.focus_displayof()
            return focus is not None and focus.winfo_toplevel() == self._window
        except (KeyError, tk.TclError):
            return False

    def _arm(self):
        if self._armed or not self._visible:
            return
        if not self._has_keyboard_focus():
            self._status.set("Zum Freigeben in die Fahrsteuerung klicken.")
            return
        try:
            setup = self._read_setup()
        except ValueError as error:
            self._status.set(str(error))
            return
        error = self._on_arm(setup)
        if error is not None:
            self._status.set(error)
            return
        self._reset_keys()
        self._armed = True
        self._armed_mode = setup.mode
        self._armed_addresses = {item.address for item in required_assignments(setup)}
        self._sync_controls()
        self.focus_set()
        self._status.set("Fahrsteuerung aktiv · Neutral.")

    def _stop(self):
        self.disarm("Fahrsteuerung gestoppt.")

    def _reset_keys(self):
        for pending in self._releases.values():
            self.after_cancel(pending)
        self._releases.clear()
        self._held.clear()
        self._axes = (0, 0)

    def disarm(self, message: str | None = None):
        was_armed = self._armed
        self._armed = False
        self._armed_addresses.clear()
        self._reset_keys()
        if was_armed:
            self._on_disarm()
            self._sync_controls()
        if message is not None:
            self._status.set(message)
        elif was_armed:
            self._status.set("Fahrsteuerung gestoppt.")

    def set_visible(self, visible: bool):
        self._visible = visible
        if not visible:
            self.disarm()

    def _focus_out(self, event):
        if self._armed and self._focus_job is None:
            self._focus_job = self.after_idle(self._check_focus)

    def _check_focus(self):
        self._focus_job = None
        if self._armed and not self._has_keyboard_focus():
            self.disarm("Fahrsteuerung gestoppt · Fensterfokus verloren.")

    def _unmap(self, event):
        if self._armed and event.widget == self._window:
            self.disarm("Fahrsteuerung gestoppt · Fenster ausgeblendet.")

    def _key_press(self, event):
        if not (self._visible and self._armed):
            return
        if not self._has_keyboard_focus():
            self.disarm("Fahrsteuerung gestoppt · Fensterfokus verloren.")
            return
        key = event.keysym.lower()
        if key in {"escape", "space"}:
            self._stop()
            return "break"
        if key not in _AXIS_KEYS:
            return
        release = self._releases.pop(key, None)
        if release is not None:
            self.after_cancel(release)
        if key not in self._held:
            self._held.add(key)
            self._send_axes()
        return "break"

    def _key_release(self, event):
        if not (self._visible and self._armed):
            return
        key = event.keysym.lower()
        if key not in _AXIS_KEYS:
            return
        if key in self._held and key not in self._releases:
            # Some Tk window systems deliver auto-repeat as a release followed by a press.
            self._releases[key] = self.after_idle(lambda: self._finish_release(key))
        return "break"

    def _finish_release(self, key):
        self._releases.pop(key, None)
        self._held.discard(key)
        if self._armed:
            if not self._has_keyboard_focus():
                self.disarm("Fahrsteuerung gestoppt · Fensterfokus verloren.")
                return
            self._send_axes()

    def _send_axes(self):
        throttle = bool(self._held & {"w", "up"}) - bool(self._held & {"s", "down"})
        turn = bool(self._held & {"d", "right"}) - bool(self._held & {"a", "left"})
        axes = (throttle if self._armed_mode == DriveMode.DRIVE else 0, turn)
        if axes == self._axes:
            return
        self._axes = axes
        self._on_axes(*axes)
        if not self._armed:
            return
        signals = []
        if axes[0]:
            signals.append("Vorwärts" if axes[0] > 0 else "Rückwärts")
        if axes[1]:
            signals.append("Rechts" if axes[1] > 0 else "Links")
        self._status.set("Fahrsteuerung aktiv · " + (" · ".join(signals) if signals else "Neutral") + ".")

    def _capture(self):
        if self._armed:
            return
        chosen = [item.address for item in self._assignments() if item.role == DriveRole.STEERING]
        if len(chosen) == 1 and chosen[0] in self._online:
            servo = self._motors.get(chosen[0])
            if (servo is not None and servo.model == ST3215 and servo.mode == POSITION_MODE
                    and servo.resolution == 1 and not servo.status
                    and 0 <= servo.min_position <= servo.position <= servo.max_position < COUNTS_PER_TURN):
                self.steering_center.set(_format_angle(servo.position * 360 / COUNTS_PER_TURN))
                self._status.set("Istwinkel als Lenkmitte übernommen.")
                return
        self._status.set("Genau einen erreichbaren Lenkservo im Winkelmodus ohne Fehler zuordnen.")

    def update_motors(self, motors, online):
        self._motors = dict(motors)
        self._online = set(online)
        if self._armed and self._armed_addresses - self._online:
            self.disarm("Fahrsteuerung gestoppt · Ein zugeordneter Motor ist offline.")
        for address in motors:
            if address not in self._rows:
                self._rows[address] = _AssignmentRow(self._motor_table, address)
                self._rows[address].lock(self._armed)
        self._layout_motors()

    def _layout_motors(self):
        visible = [address for address, row in self._rows.items() if address in self._motors or row.role.get()]
        if visible:
            self._empty.grid_remove()
        else:
            self._empty.grid()
        for address in self._rows.keys() - set(visible):
            self._rows[address].hide()
        for index, address in enumerate(sorted(visible, key=lambda route: (len(route[0]), route))):
            self._rows[address].show(index, self._motors.get(address), address in self._online)

    def _load_settings(self):
        if self._settings_path is None:
            return
        try:
            data = json.loads(self._settings_path.read_text(encoding="utf-8"))
            mode = DriveMode(data["mode"])
            fields = [
                (variable, data[key]) for variable, key in (
                    (self.rpm, "rpm"), (self.steering_center, "steering_center"),
                    (self.steering_left, "steering_left"), (self.steering_right, "steering_right"),
                )
            ]
            assignments = [
                ((item["port"], item["id"]), DriveRole(item["role"]), item["reversed"])
                for item in data["assignments"]
            ]
            if not all(
                isinstance(address[0], str) and type(address[1]) is int and 0 <= address[1] <= 253
                and type(reverse) is bool for address, _, reverse in assignments
            ):
                raise ValueError("Ungültige Motorzuordnung.")
            if not all(isinstance(value, (str, int, float)) for _, value in fields):
                raise ValueError("Ungültige Kalibrierung.")
        except FileNotFoundError:
            return
        except (OSError, KeyError, TypeError, ValueError):
            self._status.set("Gespeicherte Kalibrierung konnte nicht geladen werden.")
            return
        self.mode.set(DRIVE_MODE_LABELS[mode])
        for variable, value in fields:
            variable.set(str(value).replace(".", ","))
        for address, role, reverse in assignments:
            row = _AssignmentRow(self._motor_table, address)
            row.role.set(DRIVE_ROLE_LABELS[role])
            row.reversed.set(reverse)
            self._rows[address] = row
        self._layout_motors()

    def _save_settings(self):
        if self._settings_path is None or self._armed:
            return
        temp_path = None
        try:
            setup = self._read_setup(require_center=False)
            data = {
                "mode": setup.mode.value,
                "rpm": setup.rpm,
                "steering_center": setup.steering_center if self.steering_center.get().strip() else "",
                "steering_left": setup.steering_left,
                "steering_right": setup.steering_right,
                "assignments": [
                    {"port": item.address[0], "id": item.address[1], "role": item.role.value,
                     "reversed": item.reversed}
                    for item in setup.assignments
                ],
            }
            self._settings_path.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=self._settings_path.parent, delete=False,
            ) as file:
                temp_path = Path(file.name)
                json.dump(data, file, ensure_ascii=False, indent=2)
            temp_path.replace(self._settings_path)
        except (OSError, ValueError) as error:
            self._status.set(f"Kalibrierung konnte nicht gespeichert werden. {error}")
        else:
            self._status.set("Motorzuordnung und Kalibrierung gespeichert.")
            self._layout_motors()
        finally:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except OSError:
                    pass

    def destroy(self):
        self.set_visible(False)
        if self._focus_job is not None:
            self.after_cancel(self._focus_job)
        for sequence, binding in self._bindings.items():
            self._window.unbind(sequence, binding)
        super().destroy()
