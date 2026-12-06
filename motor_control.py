"""Windows control panel for Clanki's Waveshare servo bus."""

from itertools import count, cycle
from math import cos, isfinite, radians, sin
from os import getenv
from pathlib import Path
from queue import Empty, PriorityQueue, Queue
from threading import Event, Thread
from time import monotonic
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

from motor_bus import (
    BAUD_RATES,
    COUNTS_PER_TURN,
    DEFAULT_RPM,
    MAX_RPM,
    MAX_TURNS,
    MOTOR_OVERHEAT,
    ST3215,
    ServoBus,
    ServoError,
    enumerate_ports,
    enumerate_waveshare_ports,
)
from motor_drive import DriveMode, drive_commands, required_assignments, validate_setup
from motor_drive_panel import DrivePanel
from motor_hub import BusHub
from motor_list import MotorList, MotorListRow


MOVE_TYPES = {
    "Relativer Winkel (°)": "degrees",
    "Absoluter Winkel (°)": "angle",
    "Relative Umdrehungen": "turns",
}
MODE_NAMES = {0: "Winkelmodus", 1: "Drehzahlmodus", 2: "PWM-Modus", 3: "Umdrehungsmodus"}
TARGETED = {"move", "stop", "set_mode", "change_id"}
PROBE_ORDER = tuple(motor_id for pair in zip(cycle((1, 2, 3)), (0, *range(4, 254))) for motor_id in pair)
PORT_POLL_MS = 850
AUTO_RETRY_SECONDS = 3.0
DRIVE_KEY_TIMEOUT = 10.0

BACKGROUND = "#101827"
PANEL = "#182337"
INSET = "#101b2c"
EDGE = "#344662"
TEXT = "#edf5ff"
MUTED = "#aebed3"
ACCENT = "#67e2ba"
BLUE = "#83b9ff"
WARM = "#ffca78"
HOT = "#ff9b9f"


def reports_motion(motor):
    return bool(motor.rpm) or bool(motor.torque and motor.moving)


class BusWorker:
    """Keep serial traffic off the Tk thread and serialize access to the bus."""

    def __init__(self):
        self.tasks = PriorityQueue()
        self.events = Queue()
        self.sequence = count()
        self.cancel_scan = Event()
        self.bus = None
        self.connection = None
        self.motors = {}
        self.offline = set()
        self.partial_ids = set()
        self.motions = {}
        self.next_poll = 0
        self.next_idle = 0
        self.next_probe = 0
        self.idle_index = 0
        self.probe_ids = cycle(PROBE_ORDER)
        Thread(target=self._serve, daemon=True).start()

    def submit(self, action, *args):
        urgent = action in {"stop", "stop_all", "close"}
        if urgent:
            self.cancel_scan.set()
        if action == "scan":
            self.cancel_scan.clear()
        self.tasks.put((0 if urgent else 1, next(self.sequence), action, args))

    def _emit(self, event, *args):
        self.events.put((event, args))

    def _serve(self):
        while True:
            try:
                _, _, action, args = self.tasks.get(timeout=0.07)
            except Empty:
                self._poll()
                continue
            motor_id = args[0] if action in TARGETED else None
            try:
                if action == "close":
                    self._close()
                else:
                    getattr(self, f"_{action}")(*args)
            except Exception as error:
                self._emit("connection_error" if action == "scan" else "error", str(error), motor_id)
            finally:
                self._emit("done", action, motor_id)
            if action == "close":
                return

    def _publish(self, motor):
        self.motors[motor.id] = motor
        self.offline.discard(motor.id)
        self._emit("motor", motor)

    def _scan(self, port, baud, reopen=False):
        if self.motions:
            raise RuntimeError("Vor der Suche aktive Bewegungen beenden oder stoppen.")
        new_connection = self.connection != (port, baud)
        if new_connection:
            self._close_bus()
            self.connection = None
            self.motors.clear()
            self.offline.clear()
            self.partial_ids.clear()
            self._emit("scan_result", [], None, set())
        elif reopen and self.bus is not None:
            self._drop_bus()
        if self.bus is None:
            self._open_bus(port, baud)

        try:
            motors = self.bus.scan(cancel=self.cancel_scan)
        except OSError:
            # Windows can leave an invalid handle behind after USB is reconnected.
            self._drop_bus()
            if self.cancel_scan.is_set():
                self._emit("status", "Suche abgebrochen.")
                return
            self._open_bus(port, baud)
            try:
                motors = self.bus.scan(cancel=self.cancel_scan)
            except OSError:
                self._drop_bus()
                raise
        canceled = self.cancel_scan.is_set()
        found = {motor.id: motor for motor in motors}
        partial_ids = set(self.bus.last_scan_partial_ids)
        if not canceled:
            self.offline = self.motors.keys() - found.keys()
            self.partial_ids = partial_ids
        else:
            self.partial_ids.update(partial_ids)
        self.partial_ids.difference_update(found)
        self.motors.update(found)
        self.offline.difference_update(found)
        self._emit("scan_result", list(self.motors.values()), self.connection, set(self.offline))
        if canceled:
            self._emit("status", "Suche abgebrochen.")
        else:
            self._report_discovery(invalid_replies=self.bus.last_scan_invalid_replies)

    def _report_discovery(self, *, invalid_replies=False):
        _, baud = self.connection
        available = len(self.motors.keys() - self.offline)
        if self.partial_ids:
            ids = ", ".join(str(motor_id) for motor_id in sorted(self.partial_ids))
            self._emit("status", f"Unvollständige Messwerte für Bus-ID {ids}. Diese Motoren bleiben gesperrt.")
        elif available == 1:
            self._emit("status", "1 Motor erkannt. IDs müssen auf diesem Bus eindeutig sein.")
        elif available:
            rate = f"{baud:,}".replace(",", ".")
            self._emit("status", f"{available} Motoren erkannt ({rate} Baud).")
        elif invalid_replies:
            self._emit("status", "Fehlerhafte Servo-Antworten. Kabel und Bus-IDs einzeln prüfen.")
        else:
            self._emit("status", "Warte auf Servos.")

    def _close_bus(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except OSError:
                # The adapter may already have been removed from USB.
                pass
            finally:
                self.bus = None

    def _drop_bus(self):
        self._close_bus()
        self.offline.update(self.motors)
        self._emit("bus_lost", self.connection)

    def _open_bus(self, port, baud):
        try:
            self.bus = ServoBus(port, baud)
        except OSError as error:
            raise RuntimeError(
                f"{port} lässt sich nicht öffnen. USB prüfen oder andere Programme für den Anschluss schließen. {error}"
            ) from error
        self.connection = (port, baud)

    def _move(self, motor_id, kind, value, rpm, hold, canceled):
        if canceled.is_set():
            return
        if self.bus is None or motor_id in self.offline:
            raise RuntimeError(f"Motor {motor_id} hat keine aktuelle Verbindung.")
        if motor_id in self.motions:
            raise RuntimeError(f"Motor {motor_id} bewegt sich bereits.")
        motion = self.bus.start_move(motor_id, kind, value, rpm, hold)
        if not motion.delta:
            self._emit("status", "Sollwinkel bereits erreicht.", motor_id)
            return
        self.motions[motor_id] = motion
        self._emit("active", set(self.motions))
        self._emit("status", f"Bewegung mit {motion.rpm:.2f} U/min gestartet.", motor_id)

    def _poll(self):
        if self.bus is None:
            return
        now = monotonic()
        if self.motions and now >= self.next_poll:
            self.next_poll = now + 0.1
            for motor_id, motion in list(self.motions.items()):
                if not self.tasks.empty():
                    break
                try:
                    motor, finished = self.bus.poll(motion)
                    self._publish(motor)
                except Exception as error:
                    finished = True
                    self._emit("error", str(error), motor_id)
                else:
                    if finished:
                        detail = "Position wird gehalten" if motion.hold else "Haltekraft aus"
                        if motion.minimum_voltage is not None:
                            detail += f" · min. {motion.minimum_voltage:.1f} V · max. {motion.peak_current:.2f} A"
                        self._emit("status", f"Sollwert erreicht · {detail}.", motor_id)
                if finished:
                    del self.motions[motor_id]
                    self._emit("active", set(self.motions))
        if self.motors and now >= self.next_idle and self.tasks.empty():
            self.next_idle = now + 0.5
            motor_ids = list(self.motors)
            motor_id = motor_ids[self.idle_index % len(motor_ids)]
            self.idle_index += 1
            if motor_id not in self.motions:
                if motor_id not in self.offline:
                    self._read_idle(motor_id)
                elif not self.motions:
                    self._probe_motor(motor_id)
        if (self.bus is not None and not self.motions and now >= self.next_probe
                and self.tasks.empty()):
            self.next_probe = now + 0.18
            motor_id = next(self.probe_ids)
            if motor_id not in self.motors or motor_id in self.offline:
                self._probe_motor(motor_id)

    def _read_idle(self, motor_id):
        try:
            self._publish(self.bus.read_motor(motor_id))
        except (OSError, ServoError) as error:
            if isinstance(error, OSError) and not self.motions:
                self._drop_bus()
            else:
                self.offline.add(motor_id)
                self._emit("offline", motor_id)

    def _probe_motor(self, motor_id):
        try:
            verified, motor = self.bus.probe_motor(motor_id, check_identity=True)
        except OSError:
            self._drop_bus()
            return
        except ServoError:
            return
        if motor is not None:
            self.partial_ids.discard(motor_id)
            self._publish(motor)
            self._report_discovery()
        elif verified and motor_id not in self.partial_ids:
            self.partial_ids.add(motor_id)
            self._report_discovery()

    def _stop(self, motor_id):
        try:
            self._publish(self.bus.stop(motor_id))
        except Exception as error:
            raise RuntimeError(f"Stopp für Motor {motor_id} ungeprüft. Strom trennen. {error}") from error
        self.motions.pop(motor_id, None)
        self._emit("active", set(self.motions))
        self._emit("status", "Gestoppt · Haltekraft aus.", motor_id)

    def _stop_all(self):
        self._stop_many([*self.motions, *sorted(self.motors.keys() - self.motions.keys())])

    def _stop_many(self, motor_ids):
        failures = []
        for motor_id in motor_ids:
            try:
                self._stop(motor_id)
            except Exception as error:
                failures.append(str(error))
                self._emit("error", str(error), motor_id)
        if failures:
            raise RuntimeError("Stopp nicht bestätigt. " + " ".join(failures))
        if motor_ids:
            self._emit("status", f"{len(motor_ids)} Motoren gestoppt. Haltekraft aus.")

    def _change_id(self, motor_id, new_id):
        if self.motions or self.partial_ids or self.motors.keys() - self.offline != {motor_id}:
            raise RuntimeError("Nur den Zielservo anschließen, Bewegung beenden und erneut suchen.")
        motor = self.bus.change_id(motor_id, new_id)
        self.motors.pop(motor_id, None)
        self.offline.discard(motor_id)
        self.motors[motor.id] = motor
        self._emit("id_changed", motor_id, motor)
        self._emit("status", f"Bus-ID von {motor_id} auf {motor.id} geändert.")

    def _set_mode(self, motor_id, mode):
        if self.motions:
            raise RuntimeError("Vor einem Moduswechsel alle Bewegungen beenden.")
        motor = self.bus.set_mode(motor_id, mode)
        self._publish(motor)
        self._emit("status", f"{MODE_NAMES[mode]} eingestellt.", motor_id)

    def _close(self):
        try:
            self._stop_many(list(self.motions))
        finally:
            self._close_bus()


class MotorCard(ttk.Frame):
    """One servo's telemetry and independently retained command inputs."""

    def __init__(self, parent, app, port, motor):
        super().__init__(parent, style="Motor.TFrame", padding=16)
        self.app = app
        self.port = port
        self.motor_id = motor.id
        self.address = (port, motor.id)
        self.motor = motor
        self.stale = False
        self.command_mode = None
        self.fault_latched = False
        self.armed = tk.BooleanVar(master=self)
        self.kind = tk.StringVar(master=self)
        self.amount = tk.StringVar(master=self)
        self.rpm = tk.StringVar(master=self, value=str(DEFAULT_RPM))
        self.hold = tk.BooleanVar(master=self)
        self.message = tk.StringVar(master=self)
        self.accent = (BLUE, ACCENT, "#c8a9ff", "#ffba88")[(motor.id + sum(map(ord, port))) % 4]
        self.columnconfigure(0, weight=1)
        self._build()
        self.update_motor(motor)

    def _build(self):
        heading = ttk.Frame(self, style="Panel.TFrame")
        heading.grid(row=0, column=0, sticky="ew", pady=(0, 12))
        heading.columnconfigure(0, weight=1)
        title = ttk.Label(heading, text=f"Motor {self.motor_id}", style="MotorTitle.TLabel")
        title.configure(foreground=self.accent)
        title.grid(row=0, column=0, sticky="w")
        self.arm_button = ttk.Checkbutton(
            heading, text="Steuerung freigeben", variable=self.armed,
            style="Motor.TCheckbutton", command=lambda: self.app.toggle_arm(self),
        )
        self.arm_button.grid(row=0, column=1, rowspan=2, sticky="e")
        self.mode_label = ttk.Label(heading, style="PanelMuted.TLabel")
        self.mode_label.grid(row=1, column=0, sticky="w")

        telemetry = ttk.Frame(self, style="Inset.TFrame", padding=(13, 11))
        telemetry.grid(row=1, column=0, sticky="ew")
        telemetry.columnconfigure((0, 1), weight=1, uniform="telemetry")
        thermal = ttk.Frame(telemetry, style="Inset.TFrame")
        thermal.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        ttk.Label(thermal, text="Temperatur", style="InsetMuted.TLabel").pack(anchor="w")
        self.temperature = ttk.Label(thermal, style="Reading.TLabel")
        self.temperature.pack(anchor="w")
        self.temperature_limit = ttk.Label(thermal, style="InsetMuted.TLabel")
        self.temperature_limit.pack(anchor="w")
        self.heat_track = tk.Canvas(thermal, width=108, height=10, background=INSET, highlightthickness=0)
        self.heat_track.pack(fill="x", pady=(7, 0))
        self.heat_track.bind("<Configure>", lambda event: self._draw_instruments())

        axis = ttk.Frame(telemetry, style="Inset.TFrame")
        axis.grid(row=0, column=1, sticky="nsew")
        axis.columnconfigure(1, weight=1)
        self.axis_plot = tk.Canvas(axis, width=48, height=52, background=INSET, highlightthickness=0)
        self.axis_plot.grid(row=0, column=0, rowspan=3, sticky="w", padx=(0, 6))
        self.axis_name = ttk.Label(axis, style="InsetMuted.TLabel")
        self.axis_name.grid(row=0, column=1, sticky="sw")
        self.axis_value = ttk.Label(axis, style="Axis.TLabel")
        self.axis_value.grid(row=1, column=1, sticky="w")
        self.axis_detail = ttk.Label(axis, style="InsetMuted.TLabel")
        self.axis_detail.grid(row=2, column=1, sticky="nw")

        stats = ttk.Frame(telemetry, style="Inset.TFrame")
        stats.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        stats.columnconfigure((0, 1, 2), weight=1, uniform="stats")
        self.speed = self._metric(stats, 0, "Drehzahl")
        self.voltage = self._metric(stats, 1, "Spannung")
        self.current = self._metric(stats, 2, "Strom")
        self.motor_state = ttk.Label(telemetry, style="InsetMuted.TLabel")
        self.motor_state.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))

        controls = ttk.Frame(self, style="Panel.TFrame")
        controls.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        controls.columnconfigure((0, 1), weight=1, uniform="controls")
        ttk.Label(controls, text="Bewegung", style="PanelMuted.TLabel").grid(row=0, column=0, sticky="w")
        self.kind_box = ttk.Combobox(controls, textvariable=self.kind, state="readonly")
        self.kind_box.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(3, 8))
        self.kind_box.bind("<<ComboboxSelected>>", self._change_command)

        self.amount_label = ttk.Label(controls, style="PanelMuted.TLabel")
        self.amount_label.grid(row=2, column=0, sticky="w")
        ttk.Label(controls, text="Solldrehzahl (U/min)", style="PanelMuted.TLabel").grid(row=2, column=1, sticky="w")
        self.amount_box = ttk.Entry(controls, width=10, textvariable=self.amount)
        self.amount_box.grid(row=3, column=0, sticky="ew", padx=(0, 6), pady=(3, 0))
        self.rpm_box = ttk.Entry(controls, width=10, textvariable=self.rpm)
        self.rpm_box.grid(row=3, column=1, sticky="ew", padx=(6, 0), pady=(3, 0))
        self.hold_box = ttk.Checkbutton(
            controls, text="Position danach halten", variable=self.hold, style="Motor.TCheckbutton",
        )
        self.hold_box.grid(row=4, column=0, columnspan=2, sticky="w", pady=(7, 8))
        self.move_button = ttk.Button(
            controls, text="Bewegen", style="Primary.TButton", command=lambda: self.app.move(self),
        )
        self.move_button.grid(row=5, column=0, sticky="ew", padx=(0, 6))
        self.stop_button = ttk.Button(
            controls, text="Stopp", style="Stop.TButton", command=lambda: self.app.stop(self),
        )
        self.stop_button.grid(row=5, column=1, sticky="ew", padx=(6, 0))

        setup = ttk.Frame(self, style="Panel.TFrame")
        setup.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        self.mode_button = ttk.Button(setup, text="Modus ändern…", command=self._open_mode_menu)
        self.mode_button.pack(side="left")
        self.mode_menu = tk.Menu(self, tearoff=False)
        for mode in (0, 3):
            self.mode_menu.add_command(label=MODE_NAMES[mode], command=lambda target=mode: self.app.change_mode(self, target))
        self.id_button = ttk.Button(setup, text="Bus-ID ändern…", command=lambda: self.app.change_id(self))
        self.id_button.pack(side="right")
        self.card_status = ttk.Label(self, textvariable=self.message, style="PanelMuted.TLabel", wraplength=313)
        self.card_status.grid(row=4, column=0, sticky="ew", pady=(7, 0))
        self.bind("<Configure>", lambda event: self.card_status.configure(wraplength=max(200, event.width - 34)))

    def _metric(self, parent, column, name):
        metric = ttk.Frame(parent, style="Inset.TFrame")
        metric.grid(row=0, column=column, sticky="w")
        ttk.Label(metric, text=name, style="InsetMuted.TLabel").pack(anchor="w")
        value = ttk.Label(metric, style="InsetValue.TLabel")
        value.pack(anchor="w")
        return value

    def _open_mode_menu(self):
        for index, mode in enumerate((0, 3)):
            self.mode_menu.entryconfigure(index, state="disabled" if self.motor.mode == mode else "normal")
        try:
            self.mode_menu.tk_popup(self.mode_button.winfo_rootx(),
                                    self.mode_button.winfo_rooty() + self.mode_button.winfo_height())
        finally:
            self.mode_menu.grab_release()

    def update_motor(self, motor, *, stale=False, active=False):
        self.motor = motor
        self.stale = stale
        self.active = active
        if motor.mode != self.command_mode:
            self._default_command()
        self._render_readings()

    def _default_command(self):
        motor = self.motor
        self.command_mode = motor.mode
        if motor.mode == 3:
            choices = ("Relative Umdrehungen", "Relativer Winkel (°)")
            amount = "0,05"
        else:
            choices = ("Relativer Winkel (°)", "Absoluter Winkel (°)")
            forward = motor.max_position - motor.position
            backward = motor.position - motor.min_position
            five_degree_ticks = round(5 * COUNTS_PER_TURN / 360)
            direction = 1 if forward >= five_degree_ticks or forward >= backward else -1
            room = forward if direction == 1 else backward
            amount = ""
            if min(forward, backward) >= 0 and room > 0:
                value = direction * min(5, room * 360 / COUNTS_PER_TURN)
                amount = f"{value:.2f}".rstrip("0").rstrip(".").replace(".", ",")
        self.kind_choices = choices
        self.kind_box.configure(values=self.kind_choices)
        self.kind.set(choices[0])
        self.amount.set(amount)
        self._change_command()

    def _change_command(self, event=None):
        kind = MOVE_TYPES[self.kind.get()]
        label = {
            "angle": "Zielwinkel (°)",
            "degrees": "Winkeländerung (±°)",
            "turns": "Umdrehungen (±)",
        }[kind]
        self.amount_label.configure(text=label)

    def _thermal_color(self):
        motor = self.motor
        if self.stale:
            return MUTED
        limit = motor.temperature_limit
        if motor.status & MOTOR_OVERHEAT or (limit is not None and motor.temperature >= limit):
            return HOT
        if limit is not None and limit - motor.temperature <= 10:
            return WARM
        return self.accent

    def _render_readings(self):
        motor = self.motor
        color = self._thermal_color()
        model = "ST3215" if motor.model == ST3215 else f"Modell {motor.model}"
        self.mode_label.configure(text=f"{self.port} · {model} · {MODE_NAMES.get(motor.mode, f'Modus {motor.mode}')}")
        self.temperature.configure(text=f"{motor.temperature} °C", foreground=color)
        limit = f"Limit {motor.temperature_limit} °C" if motor.temperature_limit is not None else "Limit unbekannt"
        self.temperature_limit.configure(text="Letzter Messwert" if self.stale else limit)
        turns = motor.mode == 3
        self.axis_name.configure(text="Noch zu drehen" if turns else "Position")
        position = motor.position / COUNTS_PER_TURN
        self.axis_value.configure(
            text=(f"{position:+.3f} U" if turns else f"{position * 360:.1f}°").replace(".", ","),
            foreground=MUTED if self.stale else TEXT,
        )
        low, high = (round(value * 360 / COUNTS_PER_TURN) for value in (motor.min_position, motor.max_position))
        self.axis_detail.configure(text=f"±{MAX_TURNS} U je Befehl" if turns else f"Bereich {low}–{high}°")
        self.speed.configure(text="—" if self.stale else f"{motor.rpm:.1f} U/min".replace(".", ","))
        self.voltage.configure(text="—" if self.stale else f"{motor.voltage:.1f} V".replace(".", ","))
        self.current.configure(text="—" if self.stale else f"{motor.current:.2f} A".replace(".", ","))
        other_faults = motor.status & ~MOTOR_OVERHEAT
        if self.stale:
            state = "Keine Antwort · Messwerte veraltet"
        elif color == HOT:
            state = "Überhitzt"
        elif color == WARM:
            state = "Nahe am Temperaturlimit"
        elif other_faults:
            state = f"Fehler 0x{other_faults:02X}"
        elif self.active or reports_motion(motor):
            state = "In Bewegung"
        elif motor.torque:
            state = "Position wird gehalten"
        else:
            state = "Haltekraft aus"
        if not self.stale and color in {HOT, WARM} and other_faults:
            state += f" · Fehler 0x{other_faults:02X}"
        self.motor_state.configure(text=state, foreground=color if color in {HOT, WARM} else MUTED)
        self._draw_instruments()

    def _draw_instruments(self):
        motor = self.motor
        thermal = self.heat_track
        thermal.delete("all")
        width = thermal.winfo_width()
        thermal.create_rectangle(0, 3, width, 8, fill=EDGE, outline="")
        if motor.temperature_limit and not self.stale:
            limit = motor.temperature_limit
            fraction = min(1.0, max(0.0, motor.temperature / limit))
            thermal.create_rectangle(0, 3, width * fraction, 8, fill=self._thermal_color(), outline="")
            threshold = width * max(0, limit - 10) / limit
            thermal.create_line(threshold, 1, threshold, 10, fill=WARM)

        plot = self.axis_plot
        plot.delete("all")
        color = MUTED if self.stale else self.accent
        position = motor.position / COUNTS_PER_TURN
        if motor.mode == 3:
            plot.create_line(5, 26, 43, 26, fill=EDGE, width=3)
            plot.create_line(24, 19, 24, 33, fill=EDGE, width=2)
            offset = min(1.0, max(-1.0, position / MAX_TURNS)) * 19
            plot.create_line(24, 26, 24 + offset, 26, fill=color, width=3)
        else:
            angle = radians(360 * position)
            plot.create_oval(5, 7, 43, 45, outline=EDGE, width=3)
            plot.create_line(24, 26, 24 + 14 * sin(angle), 26 - 14 * cos(angle), width=3, fill=color)
            plot.create_oval(22, 24, 26, 28, fill=color, outline="")

    def show_message(self, message, *, error=False, new_command=False):
        if new_command:
            self.fault_latched = False
        if self.fault_latched and not error:
            return
        self.fault_latched = error
        self.message.set(message)
        self.card_status.configure(foreground=HOT if error else MUTED)



class MotorControl:
    def __init__(self, root):
        self.root = root
        self.hub = BusHub(BusWorker)
        self.cards = {}
        self.visible = set()
        self.online = set()
        self.active = set()
        self.pending = set()
        self.pending_moves = {}
        self.adapters = set()
        self.open_bauds = {}
        self.retry_at = {}
        self.bus_status = {}
        self.bus_faults = set()
        self.port_names = []
        self.stop_waiting = set()
        self.stop_failed = set()
        self.drive_setup = None
        self.drive_addresses = set()
        self.drive_wanted = {}
        self.drive_sent = {}
        self.drive_touched = set()
        self.drive_stopping = set()
        self.drive_steering_used = False
        self.drive_deadline = None
        self.closing = False
        self.close_errors = set()
        self.fault_latched = False
        self.column_capacity = 2
        self.status = tk.StringVar()
        self.summary = tk.StringVar(value="Keine Adapter verbunden")
        self.bus_overview = tk.StringVar(value="Waveshare wird automatisch am USB-Anschluss erkannt.")
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value=str(BAUD_RATES[0]))
        root.title("Clanki Motorsteuerung")
        root.minsize(710, 560)
        root.geometry("1130x730")
        root.configure(background=BACKGROUND)
        root.protocol("WM_DELETE_WINDOW", self._close)
        self._build()
        self.port.trace_add("write", self._refresh_port_selection)
        self.baud.trace_add("write", self._baud_changed)
        self._sync_controls()
        root.after(70, self._drain_events)
        root.after_idle(self._watch_ports)

    def _build(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure(".", font=("Segoe UI", 10), background=BACKGROUND, foreground=TEXT)
        style.configure("Title.TLabel", font=("Segoe UI", 23, "bold"))
        style.configure("Muted.TLabel", foreground=MUTED)
        style.configure("Panel.TFrame", background=PANEL)
        style.configure("Motor.TFrame", background=PANEL, bordercolor=EDGE, borderwidth=1, relief="solid")
        style.configure("Inset.TFrame", background=INSET)
        style.configure("PanelMuted.TLabel", background=PANEL, foreground=MUTED)
        style.configure("MotorTitle.TLabel", background=PANEL, font=("Segoe UI", 18, "bold"))
        style.configure("Reading.TLabel", background=INSET, font=("Segoe UI", 22, "bold"))
        style.configure("Axis.TLabel", background=INSET, font=("Segoe UI", 17, "bold"))
        style.configure("InsetMuted.TLabel", background=INSET, foreground=MUTED, font=("Segoe UI", 9))
        style.configure("InsetValue.TLabel", background=INSET, font=("Segoe UI", 11, "bold"))
        style.configure("TButton", background=EDGE, bordercolor=EDGE, lightcolor=EDGE, darkcolor=EDGE, padding=(9, 5))
        style.map("TButton", background=[("disabled", PANEL), ("active", "#415976")],
                  foreground=[("disabled", "#8395ad")])
        style.configure("Primary.TButton", background=ACCENT, foreground="#101f20", font=("Segoe UI", 10, "bold"))
        style.map("Primary.TButton", background=[("disabled", EDGE), ("active", "#91f3d4")],
                  foreground=[("disabled", "#a4b2c7")])
        style.configure("Stop.TButton", background="#522c39", foreground="#ffc6c8", bordercolor="#6f3a49")
        style.map("Stop.TButton", background=[("disabled", PANEL), ("active", "#683749")],
                  foreground=[("disabled", "#8395ad")])
        for kind in ("TCombobox", "TEntry"):
            style.configure(kind, fieldbackground=INSET, foreground=TEXT, bordercolor=EDGE,
                            lightcolor=EDGE, darkcolor=EDGE, padding=4, insertcolor=TEXT, arrowcolor=TEXT)
            style.map(kind, fieldbackground=[("disabled", PANEL), ("readonly", INSET)],
                      foreground=[("disabled", "#8395ad"), ("readonly", TEXT)])
        style.configure("Motor.TCheckbutton", background=PANEL, indicatorbackground=INSET, indicatormargin=4)
        style.map("Motor.TCheckbutton", background=[("active", PANEL)],
                  indicatorbackground=[("selected", ACCENT)], foreground=[("disabled", "#8395ad")])
        style.configure("Vertical.TScrollbar", background=EDGE, troughcolor=BACKGROUND, bordercolor=BACKGROUND,
                        lightcolor=EDGE, darkcolor=EDGE, arrowcolor=MUTED)
        style.configure("TNotebook", borderwidth=0)
        style.configure("TNotebook.Tab", background=BACKGROUND, foreground=MUTED, padding=(12, 6))
        style.map("TNotebook.Tab", background=[("selected", PANEL), ("active", EDGE)],
                  foreground=[("selected", TEXT)])
        self.root.option_add("*TCombobox*Listbox.background", INSET)
        self.root.option_add("*TCombobox*Listbox.foreground", TEXT)

        frame = ttk.Frame(self.root, padding=(20, 13))
        frame.pack(fill="both", expand=True)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(2, weight=1)

        header = ttk.Frame(frame)
        header.grid(row=0, column=0, sticky="ew", pady=(0, 12))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="Clanki Motorsteuerung", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(header, textvariable=self.summary, style="Muted.TLabel").grid(row=0, column=1, sticky="e")

        connection = ttk.Frame(frame, style="Panel.TFrame", padding=(11, 8))
        connection.grid(row=1, column=0, sticky="ew", pady=(0, 12))
        connection.columnconfigure(6, weight=1)
        ttk.Label(connection, text="Weiterer COM-Port", style="PanelMuted.TLabel").grid(
            row=0, column=0, sticky="w", padx=(0, 9),
        )
        self.port_box = ttk.Combobox(connection, width=8, textvariable=self.port, state="readonly")
        self.port_box.grid(row=0, column=1, padx=(0, 7))
        self.refresh_button = ttk.Button(connection, text="Anschlüsse", command=self._refresh_ports)
        self.refresh_button.grid(row=0, column=2, padx=(0, 11))
        ttk.Label(connection, text="Baud für alle", style="PanelMuted.TLabel").grid(row=0, column=3, padx=(0, 6))
        self.baud_box = ttk.Combobox(connection, width=9, state="readonly", values=BAUD_RATES, textvariable=self.baud)
        self.baud_box.grid(row=0, column=4, padx=(0, 8))
        self.scan_button = ttk.Button(connection, text="Motoren suchen", command=self._scan)
        self.scan_button.grid(row=0, column=5)
        self.stop_all_button = ttk.Button(connection, text="Alle stoppen", style="Stop.TButton", command=self._stop_all)
        self.stop_all_button.grid(row=0, column=7, padx=(8, 0))
        bus_overview = ttk.Label(connection, textvariable=self.bus_overview, style="PanelMuted.TLabel")
        bus_overview.grid(row=1, column=0, columnspan=8, sticky="ew", pady=(6, 0))
        connection.bind("<Configure>", lambda event: bus_overview.configure(wraplength=max(200, event.width - 22)))

        tabs = ttk.Notebook(frame)
        tabs.grid(row=2, column=0, sticky="nsew")
        viewport = ttk.Frame(tabs)
        tabs.add(viewport, text="Motorkarten")
        viewport.columnconfigure(0, weight=1)
        viewport.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(viewport, background=BACKGROUND, highlightthickness=0, borderwidth=0)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(viewport, orient="vertical", command=self.canvas.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.canvas.configure(yscrollcommand=scroll.set)
        self.card_grid = ttk.Frame(self.canvas)
        self.card_window = self.canvas.create_window((0, 0), window=self.card_grid, anchor="nw")
        self.card_grid.bind("<Configure>", lambda event: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", self._resize_cards)
        self.root.bind("<MouseWheel>", self._scroll_cards, add="+")
        self.empty = ttk.Label(
            self.card_grid, text="Motoren erscheinen automatisch, sobald Waveshare und Servos verbunden und versorgt sind.",
            style="Muted.TLabel", padding=(14, 23), wraplength=480,
        )
        self.empty.grid(row=0, column=0, sticky="w")
        self.motor_list = MotorList(
            tabs, on_arm=lambda address: self.toggle_arm(self.cards[address]),
            on_kind=lambda address: self.cards[address]._change_command(),
            on_mode=lambda address, mode: self.change_mode(self.cards[address], mode),
            on_move=lambda address: self.move(self.cards[address]),
            on_stop=lambda address: self.stop(self.cards[address]),
        )
        tabs.add(self.motor_list, text="Befehlsliste")
        data_dir = Path(getenv("LOCALAPPDATA") or Path.home() / ".local" / "share")
        self.drive_panel = DrivePanel(
            tabs, on_arm=self._arm_drive, on_disarm=self._disarm_drive, on_axes=self._drive_axes,
            settings_path=data_dir / "Clanki" / "drive.json",
        )
        tabs.add(self.drive_panel, text="Fahren")
        tabs.bind("<<NotebookTabChanged>>", lambda _: self.drive_panel.set_visible(tabs.select() == str(self.drive_panel)))

        footer = ttk.Frame(frame)
        footer.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        footer.columnconfigure(0, weight=1)
        self.status_line = ttk.Label(footer, textvariable=self.status, style="Muted.TLabel", wraplength=920)
        self.status_line.grid(row=0, column=0, sticky="w")
        ttk.Label(footer, text="Stopp löst die Haltekraft.", style="Muted.TLabel").grid(row=1, column=0, sticky="w", pady=(4, 0))
        footer.bind("<Configure>", lambda event: self.status_line.configure(wraplength=event.width))

    def _resize_cards(self, event):
        self.canvas.itemconfigure(self.card_window, width=event.width)
        capacity = 2 if event.width >= 825 else 1
        if capacity != self.column_capacity:
            self.column_capacity = capacity
            self._layout_cards()

    def _scroll_cards(self, event):
        widget = self.root.winfo_containing(event.x_root, event.y_root)
        if isinstance(widget, ttk.Combobox) or not event.delta:
            return
        if widget and str(widget).startswith(str(self.canvas)):
            units = max(1, abs(event.delta) // 120)
            self.canvas.yview_scroll(-units if event.delta > 0 else units, "units")

    def _layout_cards(self):
        columns = min(self.column_capacity, max(1, len(self.visible)))
        self.card_grid.columnconfigure(0, weight=1, uniform="cards")
        self.card_grid.columnconfigure(1, weight=int(columns == 2), uniform="cards" if columns == 2 else "")
        if self.visible:
            self.empty.grid_remove()
        else:
            self.empty.grid()
        for motor_id, card in self.cards.items():
            if motor_id not in self.visible:
                card.grid_remove()
        for index, motor_id in enumerate(sorted(self.visible)):
            row, column = divmod(index, columns)
            gap = (0, 6) if columns == 2 and column == 0 else (6, 0) if columns == 2 else 0
            self.cards[motor_id].grid(row=row, column=column, sticky="nsew", padx=gap, pady=(0, 12))

    def _watch_ports(self):
        if not self.closing:
            self._refresh_ports()
            self.root.after(PORT_POLL_MS, self._watch_ports)

    def _refresh_ports(self, *, start_scans=True):
        if self.closing:
            return
        try:
            ports = [port.upper() for port in enumerate_ports()]
            automatic = {port.upper() for port in enumerate_waveshare_ports()} & set(ports)
        except Exception as error:
            self._status(f"Anschlüsse konnten nicht gelesen werden. {error}", error=True, sticky=False)
            return
        if ports != self.port_names:
            self.port_names = ports
            self.port_box.configure(values=("", *ports))
        manual = self.port.get()
        desired = automatic | ({manual} if manual in ports else set())
        detached = self.adapters - desired
        self.adapters = desired
        for port in detached:
            self._detach_port(port)
        for port in sorted(desired):
            if self.hub.ensure(port) and start_scans and self.open_bauds.get(port) != self._baud():
                if monotonic() >= self.retry_at.get(port, 0):
                    self._scan_port(port, automatic=True)
        self._sync_controls()

    def _refresh_port_selection(self, *_):
        self._refresh_ports()

    def _baud_changed(self, *_):
        self.retry_at.clear()
        self._refresh_ports()

    def _baud(self):
        return int(self.baud.get())

    def _status(self, message, *, error=False, sticky=True):
        if self.fault_latched and not (error and sticky):
            return
        self.fault_latched = error and sticky
        self.status.set(message)
        self.status_line.configure(foreground=HOT if error else MUTED)

    def _port_status(self, port, message, *, error=False, sticky=True):
        if port in self.bus_faults and not (error and sticky):
            return
        if error and sticky:
            self.bus_faults.add(port)
        else:
            self.bus_faults.discard(port)
        self.bus_status[port] = message

    def _run(self, port, action, *args, status=None, automatic=False):
        motor_id = args[0] if action in TARGETED else None
        address = (port, motor_id)
        if not self.hub.submit(port, action, *args):
            return False
        self.pending.add((port, action, motor_id))
        if motor_id is not None:
            self.cards[address].show_message(status or "", new_command=True)
        else:
            if not automatic:
                self.bus_faults.discard(port)
            if status:
                self._port_status(port, status)
        self._sync_controls()
        return True

    def _scan(self):
        self._refresh_ports(start_scans=False)
        for port in sorted(self.adapters):
            self._scan_port(port, automatic=False)

    def _scan_port(self, port, *, automatic):
        if self.closing or self._bus_busy(port) or any(address[0] == port for address in self.drive_addresses):
            return
        self.retry_at[port] = monotonic() + AUTO_RETRY_SECONDS
        self._run(
            port, "scan", port, self._baud(), port not in self.open_bauds,
            status="Automatische Suche …" if automatic else "Suche nach Bus-IDs …", automatic=automatic,
        )

    def _bus_busy(self, port):
        return any(origin == port for origin, _ in self.active) or any(
            origin == port for origin, _, _ in self.pending
        )

    def _busy(self, address):
        port, motor_id = address
        return address in self.active or (port, "move", motor_id) in self.pending

    def _route_ready(self, card):
        return (not self.closing and card.address in self.online and not card.stale
                and self.open_bauds.get(card.port) == self._baud())

    def _can_control(self, card):
        blocked = any(port == card.port and (action not in {"move", "stop"} or target == card.motor_id)
                      for port, action, target in self.pending)
        return (card.address not in self.drive_addresses and self._route_ready(card)
                and card.armed.get() and not blocked and not self._busy(card.address)
                and not reports_motion(card.motor))

    def _can_move(self, card):
        motor = card.motor
        limit = motor.temperature_limit
        overheated = limit is not None and motor.temperature >= limit
        return (self._can_control(card) and motor.model == ST3215 and motor.mode in {0, 3}
                and not motor.status and not overheated)

    def _stoppable_ports(self):
        ports = set(self.open_bauds) | {port for port, _ in self.active}
        ports.update(port for port, action, _ in self.pending if action == "scan")
        return ports & set(self.hub.ports)

    def _can_stop(self, card, stoppable):
        port, motor_id = card.address
        return (not self.closing and port in stoppable and (port, "stop", motor_id) not in self.pending
                and (port, "stop_all", None) not in self.pending)

    def _isolated(self, card):
        return {key for key in self.online if key[0] == card.port} == {card.address}

    def _can_configure(self, card):
        return not self._bus_busy(card.port) and self._can_control(card) and not card.motor.status

    def _sync_controls(self):
        setup = not self.closing and not self.pending and not self.active and self.drive_setup is None
        self.refresh_button.configure(state="normal" if not self.closing else "disabled")
        for control in (self.port_box, self.baud_box):
            control.configure(state="readonly" if setup else "disabled")
        drive_ports = {port for port, _ in self.drive_addresses}
        scan = not self.closing and any(not self._bus_busy(port) for port in self.adapters - drive_ports)
        self.scan_button.configure(state="normal" if scan else "disabled")
        stoppable = self._stoppable_ports()
        can_stop_all = bool(stoppable) and not self.closing and not self.stop_waiting
        self.stop_all_button.configure(state="normal" if can_stop_all else "disabled")
        rows = []
        for address in sorted(self.visible):
            card = self.cards[address]
            scanning = (card.port, "scan", None) in self.pending
            arm = (not self.closing and not self._busy(address)
                   and (card.armed.get() or (self._route_ready(card) and not scanning)))
            movement = self._can_move(card)
            stop = self._can_stop(card, stoppable)
            configure = self._can_configure(card)
            change_mode = configure and card.motor.model == ST3215
            next_mode = 0 if card.motor.mode == 3 else 3
            for control in (card.amount_box, card.rpm_box, card.move_button):
                control.configure(state="normal" if movement else "disabled")
            card.kind_box.configure(state="readonly" if movement else "disabled")
            card.hold_box.configure(state="normal" if movement and card.motor.mode == 0 else "disabled")
            card.arm_button.configure(state="normal" if arm else "disabled")
            card.stop_button.configure(state="normal" if stop else "disabled")
            card.mode_button.configure(state="normal" if change_mode else "disabled")
            card.id_button.configure(state="normal" if configure and self._isolated(card) else "disabled")
            rows.append(MotorListRow(
                address=address, motor=card.motor, kind=card.kind, amount=card.amount, rpm=card.rpm,
                armed=card.armed, hold=card.hold, kind_choices=card.kind_choices,
                mode_switch=(next_mode, f"{MODE_NAMES[next_mode]}…"), can_arm=arm, can_change_mode=change_mode,
                can_move=movement, can_stop=stop, stale=card.stale, active=address in self.active,
                message=card.message.get(),
            ))
        self.motor_list.update_rows(rows)
        self.drive_panel.update_motors({address: self.cards[address].motor for address in self.visible}, self.online)

        if self.adapters:
            armed = sum(self.cards[key].armed.get() for key in self.online)
            motors = "1 Motor" if len(self.online) == 1 else f"{len(self.online)} Motoren"
            self.summary.set(f"{len(self.adapters)} Adapter · {motors} · {armed} freigegeben")
        else:
            self.summary.set("Keine Adapter verbunden")
        listed_ports = self.adapters | {port for port, _ in self.visible}
        descriptions = [f"{port} · {self.bus_status.get(port, 'Warte auf Verbindung …')}" for port in sorted(listed_ports)]
        self.bus_overview.set("  |  ".join(descriptions) if descriptions else
                              "Waveshare wird automatisch am USB-Anschluss erkannt.")

    def toggle_arm(self, card):
        if card.armed.get():
            if not self._route_ready(card) or (card.port, "scan", None) in self.pending:
                card.armed.set(False)
        elif self._busy(card.address):
            card.armed.set(True)
        else:
            self._cancel_move(card.address)
        self._sync_controls()

    def move(self, card):
        if not self._can_move(card):
            return
        try:
            amount = float(card.amount.get().strip().replace(",", "."))
            rpm = float(card.rpm.get().strip().replace(",", "."))
            if not isfinite(amount) or not isfinite(rpm) or not 0 < rpm <= MAX_RPM:
                raise ValueError
        except ValueError:
            card.show_message(f"Bewegungswert und Drehzahl über 0 bis {MAX_RPM} U/min eingeben.", error=True)
            self._sync_controls()
            return
        self._queue_move(card.address, MOVE_TYPES[card.kind.get()], amount, rpm,
                         card.hold.get() and card.motor.mode == 0)

    def _queue_move(self, address, kind, value, rpm, hold):
        port, motor_id = address
        canceled = Event()
        self.pending_moves[address] = canceled
        if self._run(port, "move", motor_id, kind, value, rpm, hold, canceled,
                     status="Bewegung angefordert …"):
            return True
        self.pending_moves.pop(address, None)
        return False

    def _cancel_move(self, address):
        event = self.pending_moves.get(address)
        if event is not None:
            event.set()

    def stop(self, card):
        if card.address in self.drive_addresses:
            self.drive_panel.disarm()
            return
        if self._can_stop(card, self._stoppable_ports()):
            self._cancel_move(card.address)
            self._run(card.port, "stop", card.motor_id, status="Stopp angefordert …")

    def _stop_all(self):
        ports = self._stoppable_ports()
        if self.closing or self.stop_waiting:
            return
        self.stop_waiting = set(ports)
        self.fault_latched = False
        self.drive_panel.disarm()
        if not ports:
            return
        self.stop_failed.clear()
        self._status("Stopp auf allen verbundenen Bussen angefordert …")
        for event in self.pending_moves.values():
            event.set()
        for address in self.visible:
            if address[0] in ports:
                self.cards[address].show_message("Stopp angefordert …", new_command=True)
        for port in sorted(ports):
            if not self._run(port, "stop_all", status="Stopp angefordert …"):
                self.stop_failed.add(port)
                self._stop_finished(port)

    def _stop_finished(self, port):
        if port not in self.stop_waiting:
            return
        self.stop_waiting.discard(port)
        if self.stop_waiting:
            return
        if self.stop_failed:
            ports = ", ".join(sorted(self.stop_failed))
            self._status(f"Stopp auf {ports} nicht bestätigt. Falls nötig Strom trennen.", error=True)
        else:
            self._status("Stopp für alle bekannten Motoren abgeschlossen.")

    def _drive_motors(self, addresses):
        return {address: self.cards[address].motor for address in addresses
                if address in self.online and self._route_ready(self.cards[address])}

    def _arm_drive(self, setup):
        try:
            addresses = {assignment.address for assignment in required_assignments(setup)}
            motors = self._drive_motors(addresses)
            validate_setup(setup, motors)
        except ValueError as error:
            return str(error)
        if self.closing or any(self._bus_busy(port) for port, _ in addresses) or any(
            reports_motion(motor) or motor.torque not in (0, 1) for motor in motors.values()
        ):
            return "Für die Tastatursteuerung müssen die zugeordneten Motoren stillstehen."
        self.drive_setup = setup
        self.drive_addresses = addresses
        self._sync_controls()
        return None

    def _drive_axes(self, throttle, turn):
        if self.drive_setup is None:
            return
        center = self.drive_steering_used or (throttle != 0 and self.drive_setup.mode == DriveMode.DRIVE)
        wanted = drive_commands(self.drive_setup, throttle, turn, center_steering=center)
        self.drive_steering_used |= any(command.kind == "angle" for command in wanted.values())
        if any(command.kind == "turns" or turn for command in wanted.values()):
            if self.drive_deadline is None:
                self.drive_deadline = monotonic() + DRIVE_KEY_TIMEOUT
        else:
            self.drive_deadline = None
        self.drive_wanted = wanted
        self._service_drive()

    def _queue_drive_stop(self, address):
        self._cancel_move(address)
        port, motor_id = address
        if port in self.stop_waiting or (port, "stop", motor_id) in self.pending:
            return True
        if not self._can_stop(self.cards[address], self._stoppable_ports()):
            return False
        self.drive_stopping.add(address)
        if self._run(port, "stop", motor_id, status="Tastaturstopp angefordert …"):
            return True
        self.drive_stopping.discard(address)
        return False

    def _disarm_drive(self):
        self.drive_setup = None
        self.drive_addresses.clear()
        self.drive_wanted.clear()
        self.drive_sent.clear()
        self.drive_steering_used = False
        self.drive_deadline = None
        touched = sorted(self.drive_touched)
        self.drive_touched.clear()
        for address in touched:
            if not self._queue_drive_stop(address):
                port, motor_id = address
                self._status(f"Tastaturstopp für {port} / Motor {motor_id} nicht bestätigt.", error=True)
        self._sync_controls()

    def _service_drive(self):
        if self.drive_setup is None or self.closing:
            return
        if self.drive_deadline is not None and monotonic() >= self.drive_deadline:
            self.drive_panel.disarm("Zeitlimit erreicht. Tastatursteuerung erneut freigeben.")
            return
        motors = self._drive_motors(self.drive_addresses)
        try:
            validate_setup(self.drive_setup, motors)
        except ValueError as error:
            self.drive_panel.disarm(str(error))
            return

        for address, previous in tuple(self.drive_sent.items()):
            target = self.drive_wanted.get(address)
            if target == previous:
                continue
            del self.drive_sent[address]
            # A stationary steering axis can adopt a new angle while it holds its position.
            if previous.kind == "angle" and target is not None and not (
                self._busy(address) or reports_motion(motors[address])
            ):
                continue
            if not self._queue_drive_stop(address):
                self.drive_panel.disarm("Tastaturstopp konnte nicht gesendet werden.")
                return

        if any((port, "stop", motor_id) in self.pending for port, motor_id in self.drive_addresses):
            return
        waiting = self.drive_wanted.keys() - self.drive_sent.keys()
        if any(self._busy(address) or reports_motion(motors[address]) for address in waiting):
            return
        for address in sorted(waiting):
            command = self.drive_wanted[address]
            if not self._queue_move(address, command.kind, command.value, command.rpm, command.hold):
                self.drive_panel.disarm("Fahrbefehl konnte nicht gesendet werden.")
                return
            self.drive_sent[address] = command
            self.drive_touched.add(address)

    def change_id(self, card):
        if self._bus_busy(card.port) or not self._can_control(card) or not self._isolated(card):
            return
        if not messagebox.askokcancel(
            "Servo einzeln anschließen",
            f"Vor der ID-Änderung den Servobus an {card.port} ausschalten und dort alle anderen Servos abstecken. "
            "Jeder Servo braucht auf seinem Bus eine eindeutige ID.\n\n"
            "Nur fortfahren, wenn dieser Servo an diesem Adapter allein angeschlossen ist.", parent=self.root,
        ):
            return
        new_id = simpledialog.askinteger("Bus-ID ändern", f"Neue ID für {card.port} / Motor {card.motor_id} (0–253)",
                                         minvalue=0, maxvalue=253, parent=self.root)
        if (new_id is not None and new_id != card.motor_id and not self._bus_busy(card.port)
                and self._can_control(card) and self._isolated(card)):
            self._run(card.port, "change_id", card.motor_id, new_id, status=f"Bus-ID wird auf {new_id} geändert …")

    def change_mode(self, card, mode):
        if not self._can_configure(card) or card.motor.model != ST3215 or mode == card.motor.mode:
            return
        if mode == 3:
            detail = "Nur für ein unbelastetes Rad oder eine frei drehende Welle mit unbegrenztem Weg verwenden."
        else:
            detail = "Die zuletzt in dieser Verbindung gespeicherten Winkelgrenzen werden wiederhergestellt, sofern vorhanden."
        if messagebox.askokcancel(
            "Motormodus ändern",
            f"{card.port} / Motor {card.motor_id} auf {MODE_NAMES[mode]} stellen? Die Änderung wird am Servo "
            f"gespeichert und löst die Haltekraft.\n\n{detail}", parent=self.root,
        ) and self._can_configure(card) and card.motor.model == ST3215 and mode != card.motor.mode:
            self._run(card.port, "set_mode", card.motor_id, mode, status="Motormodus wird geändert …")

    def _card(self, port, motor):
        address = (port, motor.id)
        if address not in self.cards:
            self.cards[address] = MotorCard(self.card_grid, self, port, motor)
        return self.cards[address]

    def _show_scan_result(self, port, motors, connection, stale_ids):
        if connection is None:
            self._show_connection_lost(port)
            return
        self.open_bauds[port] = connection[1]
        self.online.difference_update({key for key in self.online if key[0] == port})
        for motor in motors:
            card = self._card(port, motor)
            self.visible.add(card.address)
            card.update_motor(motor, stale=motor.id in stale_ids)
            if motor.id not in stale_ids:
                self.online.add(card.address)
        for address in self.visible - self.online:
            if address[0] == port:
                self._mark_stale(address)
        self._layout_cards()

    def _show_motor(self, port, motor):
        if port not in self.open_bauds:
            return
        card = self._card(port, motor)
        address = card.address
        self.online.add(address)
        card.update_motor(motor, active=address in self.active)
        if address not in self.visible:
            self.visible.add(address)
            self._layout_cards()

    def _mark_stale(self, address):
        self.online.discard(address)
        card = self.cards[address]
        card.armed.set(False)
        card.update_motor(card.motor, stale=True)
        self._cancel_move(address)

    def _show_connection_lost(self, port):
        self.open_bauds.pop(port, None)
        for address in self.visible:
            if address[0] == port:
                self._mark_stale(address)

    def _detach_port(self, port):
        self._show_connection_lost(port)
        self._port_status(port, "USB-Verbindung getrennt.")
        self.retry_at.pop(port, None)
        self.active.difference_update({key for key in self.active if key[0] == port})
        self.pending.difference_update({item for item in self.pending if item[0] == port})
        self.drive_stopping.difference_update({address for address in self.drive_stopping if address[0] == port})
        for address in tuple(self.pending_moves):
            if address[0] == port:
                self.pending_moves.pop(address).set()
        if port in self.stop_waiting:
            self.stop_failed.add(port)
            self._stop_finished(port)
        self.hub.retire(port)

    def _show_id_change(self, port, old, motor):
        old_address = (port, old)
        self.cards[old_address].armed.set(False)
        self.visible.discard(old_address)
        self.online.discard(old_address)
        self._show_motor(port, motor)
        self._layout_cards()

    def _show_active(self, port, motor_ids):
        previous = {address for address in self.active if address[0] == port}
        current = {(port, motor_id) for motor_id in motor_ids}
        self.active.difference_update(previous)
        self.active.update(current)
        for address in (previous ^ current) & self.visible:
            card = self.cards[address]
            card.update_motor(card.motor, stale=card.stale, active=address in current)
        if any(address in self.drive_sent and self.drive_sent[address].kind == "turns"
               for address in previous - current):
            self.drive_panel.disarm("Umdrehungsgrenze erreicht. Tastatursteuerung erneut freigeben.")

    def _drain_events(self):
        updated = False
        for port, event, args in self.hub.drain():
            updated = True
            if self.closing:
                if event == "error":
                    self.close_errors.add(f"{port} · {args[0]}")
                continue
            if port not in self.hub.ports and event != "error":
                continue
            match event:
                case "motor":
                    self._show_motor(port, *args)
                case "status" | "error" | "connection_error":
                    message, *target = args
                    error = event != "status"
                    motor_id = target[0] if target else None
                    address = (port, motor_id)
                    if address in self.cards:
                        self.cards[address].show_message(message, error=error)
                        if event == "error":
                            if address in self.drive_addresses:
                                self.drive_panel.disarm(f"{port} / Motor {motor_id} · {message}")
                            if address in self.drive_stopping:
                                self._status(f"{port} / Motor {motor_id} · {message}", error=True)
                    else:
                        self._port_status(port, message, error=error, sticky=event != "connection_error")
                        if event == "error" and port in self.stop_waiting:
                            self.stop_failed.add(port)
                case "active":
                    self._show_active(port, *args)
                case "offline":
                    address = (port, args[0])
                    if address in self.visible:
                        self._mark_stale(address)
                case "scan_result":
                    self._show_scan_result(port, *args)
                case "bus_lost":
                    self._show_connection_lost(port)
                    if (port, "scan", None) not in self.pending:
                        self._port_status(port, "USB-Verbindung unterbrochen. Automatischer Neuaufbau …")
                case "id_changed":
                    self._show_id_change(port, *args)
                case "done":
                    action, motor_id = args
                    self.pending.discard((port, action, motor_id))
                    if action == "move":
                        self.pending_moves.pop((port, motor_id), None)
                    elif action == "stop":
                        self.drive_stopping.discard((port, motor_id))
                    elif action == "stop_all":
                        self._stop_finished(port)
        if self.closing and not self.hub.has_workers:
            if self.close_errors:
                messagebox.showerror("Motorsteuerung beenden", "\n".join(sorted(self.close_errors)), parent=self.root)
            self.root.destroy()
            return
        if updated:
            self._sync_controls()
        self._service_drive()
        self.root.after(70, self._drain_events)

    def _close(self):
        if not self.closing:
            self.drive_panel.disarm()
            self.closing = True
            for event in self.pending_moves.values():
                event.set()
            self.hub.close()
            self._sync_controls()


if __name__ == "__main__":
    window = tk.Tk()
    MotorControl(window)
    window.mainloop()
