"""USB control for a Waveshare RoArm-M2-S with the stock gripper."""

import argparse
import json
import math
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from tkinter import ttk

from serial import Serial, SerialException
from serial.tools.list_ports import comports


# https://www.waveshare.com/wiki/RoArm-M2-S_Robotic_Arm_Control
JOINTS = (
    ("Base", "b", -179, 179),
    ("Shoulder", "s", -90, 90),
    ("Elbow", "e", 0, 179),
    ("Gripper (stock mode)", "t", 62, 180),
)
TORQUE_FIELDS = ("torswitchB", "torswitchS", "torswitchE", "torswitchH")
FEEDBACK_FIELDS = "xyzbset"
JOG_DEGREES = 2
JOG_SPEED = 5
JOG_ACCELERATION = 5
MIN_SUPPLY_CENTIVOLTS = 700

COLORS = {
    "window": "#10151c",
    "surface": "#19222d",
    "border": "#344354",
    "text": "#f2f6fb",
    "muted": "#a9b9cb",
    "quiet": "#8296ac",
    "button": "#28384a",
    "hover": "#354b62",
    "pressed": "#425a73",
    "disabled": "#212c38",
    "accent": "#ffbd79",
    "accent_hover": "#ffd2a5",
    "accent_pressed": "#e9a160",
    "ink": "#22170e",
    "ready": "#87ddaf",
    "warning": "#ffd09b",
}


class RoArmError(Exception):
    """The arm did not complete the requested operation."""


class RoArmNotReady(RoArmError):
    """The controller responds, but usable servo feedback is unavailable."""


class RoArm:
    def __init__(self, port):
        self.serial = Serial(baudrate=115200, timeout=0.1, write_timeout=0.5)
        self.serial.port = port
        # The ESP32 reset/boot pins can be wired to the USB modem lines.
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.open()

    def close(self):
        self.serial.close()

    def _send(self, command):
        data = (json.dumps(command, separators=(",", ":"), allow_nan=False) + "\n").encode("ascii")
        if self.serial.write(data) != len(data):
            raise RoArmError("USB write was incomplete.")

    def feedback(self):
        self.serial.reset_input_buffer()
        self._send({"T": 105})
        deadline = time.monotonic() + 1.5
        partial = bytearray()
        servo_error = False
        while time.monotonic() < deadline:
            partial.extend(self.serial.read_until(size=2048))
            if len(partial) > 2048:
                partial.clear()
            if not partial.endswith(b"\n"):
                continue
            line = partial.decode("ascii", errors="replace").strip()
            partial.clear()
            if line.startswith("Servo ID:") and "status: failed" in line:
                servo_error = True
            try:
                reading = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(reading, dict) or reading.get("T") != 1051:
                continue
            if any(field in reading for field in ("r", "g", "tit")) or not all(
                field in reading for field in FEEDBACK_FIELDS
            ):
                raise RoArmError("Feedback did not match the RoArm-M2-S format.")
            voltage = reading.get("v")
            low_voltage = type(voltage) in (int, float) and not (
                math.isfinite(voltage) and voltage >= MIN_SUPPLY_CENTIVOLTS
            )
            if servo_error or low_voltage:
                raise RoArmNotReady(
                    "USB connected. Servo power or feedback is unavailable. "
                    "Check the external 12 V adapter and arm power switch, then retry."
                )
            if not all(
                type(reading.get(field)) in (int, float) and math.isfinite(reading[field])
                for field in FEEDBACK_FIELDS
            ):
                raise RoArmError("The arm returned invalid pose values.")
            return reading
        raise RoArmError("No pose feedback. Check the arm's external power and the center USB-C port marked USB.")

    def jog(self, index, direction, cancel):
        name, key, minimum, maximum = JOINTS[index]
        reading = self.feedback()
        if reading.get(TORQUE_FIELDS[index]) == 0:
            raise RoArmError(f"{name} torque is off.")

        current = math.degrees(reading[key])
        target = min(maximum, max(minimum, current + direction * JOG_DEGREES))
        step = direction * (target - current)
        if not 0.1 <= step <= JOG_DEGREES + 0.001:
            raise RoArmError(f"{name} is at or outside the jog limit in that direction.")
        if cancel.is_set():
            raise RoArmError("Jog canceled.")

        self._send({
            "T": 121, "joint": index + 1, "angle": round(target, 3),
            "spd": JOG_SPEED, "acc": JOG_ACCELERATION,
        })
        time.sleep(0.7)
        return self.feedback(), target


class ControlPanel:
    def __init__(self, window):
        self.window = window
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.arm = None
        self.connected = False
        self.busy = False
        self.feedback_ok = False
        self.torque_off = (False,) * len(JOINTS)
        self.closing = False
        self.cancel = Event()
        self.enabled = tk.BooleanVar(window)
        self.status = tk.StringVar(window)
        self.connection_state = tk.StringVar(window)
        self.motion_state = tk.StringVar(window)
        self.angles = {}
        self.scales = []
        self.joint_positions = [None] * len(JOINTS)
        self.joint_states = []
        self.jog_buttons = []
        self.telemetry = {key: tk.StringVar(window, "—") for key in "xyzv"}

        window.title("RoArm-M2-S USB Control")
        window.configure(background=COLORS["window"])
        window.geometry("930x660")
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.columnconfigure(0, weight=1)
        window.rowconfigure(0, weight=1)
        self.configure_styles()

        panel = ttk.Frame(window, style="Workspace.TFrame", padding=(26, 22))
        panel.grid(sticky="nsew")
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(2, weight=1)

        header = ttk.Frame(panel, style="Workspace.TFrame")
        header.grid(row=0, sticky="ew", pady=(0, 16))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="RoArm Control", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(header, text="Waveshare RoArm-M2-S", style="Subtitle.TLabel").grid(row=1, column=0, sticky="w")
        self.link_badge = ttk.Label(header, textvariable=self.connection_state, style="NeutralBadge.TLabel")
        self.link_badge.grid(row=0, column=1, rowspan=2, sticky="e")

        connection = ttk.Frame(panel, style="Surface.TFrame", padding=(14, 10))
        connection.grid(row=1, sticky="ew", pady=(0, 17))
        self.build_connection(connection)

        workspace = ttk.Frame(panel, style="Workspace.TFrame")
        workspace.grid(row=2, sticky="nsew")
        workspace.columnconfigure(0, weight=1)
        workspace.columnconfigure(1, minsize=224)
        workspace.rowconfigure(1, weight=1)
        ttk.Label(workspace, text="Joint controls", style="Section.TLabel").grid(row=0, column=0, sticky="w", pady=(0, 8))

        sidebar = ttk.Frame(workspace, style="Workspace.TFrame")
        sidebar.grid(row=1, column=1, sticky="nsew", padx=(14, 0))
        sidebar.columnconfigure(0, weight=1)
        self.build_sidebar(sidebar)

        joints = ttk.Frame(workspace, style="Workspace.TFrame")
        joints.grid(row=1, column=0, sticky="nsew")
        for column in range(2):
            joints.columnconfigure(column, weight=1, uniform="joint")
            joints.rowconfigure(column, weight=1, uniform="joint")
        for index in range(len(JOINTS)):
            self.build_joint_card(joints, index)

        footer = ttk.Frame(panel, style="Workspace.TFrame")
        footer.grid(row=3, sticky="ew", pady=(13, 0))
        footer.columnconfigure(1, weight=1)
        self.status_marker = ttk.Label(footer, text="●", style="StatusNeutral.TLabel")
        self.status_marker.grid(row=0, column=0, sticky="nw", padx=(0, 9))
        status_text = ttk.Label(footer, textvariable=self.status, style="Subtitle.TLabel", justify="left")
        status_text.grid(row=0, column=1, sticky="ew")
        footer.bind("<Configure>", lambda event: status_text.configure(wraplength=max(200, event.width - 26)))
        self.refresh_ports()
        window.update_idletasks()
        window.minsize(panel.winfo_reqwidth(), panel.winfo_reqheight())

    def configure_styles(self):
        palette = COLORS
        style = ttk.Style(self.window)
        style.theme_use("clam")
        style.configure("Workspace.TFrame", background=palette["window"])
        style.configure(
            "Surface.TFrame", background=palette["surface"], bordercolor=palette["border"],
            relief="solid", borderwidth=1,
        )
        for name, font, background, foreground in (
            ("Title", ("Segoe UI", 29, "bold"), "window", "text"),
            ("Section", ("Segoe UI", 13, "bold"), "window", "text"),
            ("Subtitle", ("Segoe UI", 10), "window", "muted"),
            ("Heading", ("Segoe UI", 12, "bold"), "surface", "text"),
            ("Hint", ("Segoe UI", 9), "surface", "muted"),
            ("TorqueReady", ("Segoe UI", 9), "surface", "ready"),
            ("TorqueOff", ("Segoe UI", 9), "surface", "warning"),
            ("Unit", ("Segoe UI", 9), "surface", "quiet"),
            ("Angle", ("Consolas", 26, "bold"), "surface", "text"),
            ("Range", ("Consolas", 9), "surface", "quiet"),
            ("Measure", ("Consolas", 12, "bold"), "surface", "text"),
            ("StatusNeutral", ("Segoe UI", 9), "window", "quiet"),
            ("StatusReady", ("Segoe UI", 9), "window", "ready"),
            ("StatusWarning", ("Segoe UI", 9), "window", "warning"),
        ):
            style.configure(f"{name}.TLabel", font=font, background=palette[background], foreground=palette[foreground])

        for state, foreground, background in (
            ("Neutral", "muted", "button"), ("Ready", "ready", "#223d36"), ("Warning", "warning", "#3f322b"),
        ):
            style.configure(
                f"{state}Badge.TLabel", font=("Segoe UI", 9, "bold"), padding=(9, 4),
                background=palette.get(background, background), foreground=palette[foreground],
            )

        for name, font, padding, colors in (
            ("Control", ("Segoe UI", 10, "bold"), (12, 6), ("button", "hover", "pressed", "text")),
            ("Connect", ("Segoe UI", 10, "bold"), (14, 6), ("accent", "accent_hover", "accent_pressed", "ink")),
            ("Jog", ("Segoe UI", 12, "bold"), (10, 7), ("button", "hover", "pressed", "text")),
        ):
            base, hover, pressed, foreground = colors
            button = f"{name}.TButton"
            style.configure(
                button, font=font, padding=padding, background=palette[base], foreground=palette[foreground],
                bordercolor=palette["border"], lightcolor=palette[base], darkcolor=palette[base],
                focuscolor=palette["accent"] if foreground == "text" else palette["ink"],
            )
            style.map(
                button, background=[("disabled", palette["disabled"]), ("pressed", palette[pressed]), ("active", palette[hover])],
                foreground=[("disabled", palette["quiet"])],
                bordercolor=[("focus", palette["accent"]), ("disabled", palette["border"])],
            )

        style.configure(
            "Port.TCombobox", padding=(7, 5), background=palette["button"], fieldbackground=palette["window"],
            foreground=palette["text"], arrowcolor=palette["muted"], bordercolor=palette["border"],
            lightcolor=palette["border"], darkcolor=palette["border"], selectbackground=palette["window"],
            selectforeground=palette["text"],
        )
        style.map(
            "Port.TCombobox", fieldbackground=[("disabled", palette["disabled"]), ("readonly", palette["window"])],
            foreground=[("disabled", palette["muted"])], bordercolor=[("focus", palette["accent"])],
        )
        self.window.option_add("*TCombobox*Listbox.background", palette["surface"])
        self.window.option_add("*TCombobox*Listbox.foreground", palette["text"])
        self.window.option_add("*TCombobox*Listbox.selectBackground", palette["hover"])
        style.configure(
            "Motion.TCheckbutton", font=("Segoe UI", 10, "bold"), padding=(0, 4),
            background=palette["surface"], foreground=palette["text"], indicatorbackground=palette["window"],
            indicatorforeground=palette["ink"], focuscolor=palette["accent"],
        )
        style.map(
            "Motion.TCheckbutton", background=[("active", palette["surface"])],
            foreground=[("disabled", palette["quiet"])],
            indicatorbackground=[("selected", palette["accent"]), ("disabled", palette["disabled"])],
        )
        style.configure("Divider.TSeparator", background=palette["border"])

    def build_connection(self, connection):
        connection.columnconfigure(4, weight=1)
        ttk.Label(connection, text="USB port", style="Hint.TLabel").grid(row=0, column=0, padx=(0, 9))
        self.port = ttk.Combobox(connection, width=9, state="readonly", style="Port.TCombobox")
        self.port.grid(row=0, column=1, padx=(0, 8))
        self.port.bind("<<ComboboxSelected>>", lambda event: self.update_controls())
        self.refresh_button = ttk.Button(connection, text="Rescan", command=self.refresh_ports, style="Control.TButton")
        self.refresh_button.grid(row=0, column=2, padx=(0, 8))
        self.connection_button = ttk.Button(connection, width=11, command=self.toggle_connection, style="Connect.TButton")
        self.connection_button.grid(row=0, column=3)
        self.read_button = ttk.Button(connection, text="Read pose", command=self.read_pose, style="Control.TButton")
        self.read_button.grid(row=0, column=5)

    def build_sidebar(self, sidebar):
        motion = ttk.Frame(sidebar, style="Surface.TFrame", padding=14)
        motion.grid(row=0, sticky="ew", pady=(0, 12))
        motion.columnconfigure(0, weight=1)
        ttk.Label(motion, text="Motion", style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        self.motion_badge = ttk.Label(motion, textvariable=self.motion_state, style="NeutralBadge.TLabel")
        self.motion_badge.grid(row=0, column=1, sticky="e")
        self.enable_button = ttk.Checkbutton(
            motion, text=f"Enable {JOG_DEGREES}° jogs", variable=self.enabled,
            command=self.update_controls, style="Motion.TCheckbutton",
        )
        self.enable_button.grid(row=1, column=0, columnspan=2, sticky="w", pady=(9, 0))
        ttk.Label(
            motion, text="Clear the arm’s reach first.", style="Hint.TLabel",
        ).grid(row=2, column=0, columnspan=2, sticky="w")

        pose = ttk.Frame(sidebar, style="Surface.TFrame", padding=14)
        pose.grid(row=1, sticky="ew")
        pose.columnconfigure(1, weight=1)
        ttk.Label(pose, text="Tool position", style="Heading.TLabel").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))
        ttk.Separator(pose, style="Divider.TSeparator").grid(row=4, column=0, columnspan=3, sticky="ew", pady=(8, 6))
        for row, key, label, unit in (
            (1, "x", "X", "mm"), (2, "y", "Y", "mm"), (3, "z", "Z", "mm"), (5, "v", "Supply", "V"),
        ):
            ttk.Label(pose, text=label, style="Hint.TLabel").grid(row=row, column=0, sticky="w", pady=3)
            ttk.Label(pose, textvariable=self.telemetry[key], style="Measure.TLabel").grid(row=row, column=1, sticky="e", padx=8)
            ttk.Label(pose, text=unit, style="Unit.TLabel").grid(row=row, column=2, sticky="w")

    def build_joint_card(self, joints, index):
        name, key, minimum, maximum = JOINTS[index]
        row, column = divmod(index, 2)
        card = ttk.Frame(joints, style="Surface.TFrame", padding=(14, 11))
        card.grid(
            row=row, column=column, sticky="nsew",
            padx=(0, 6) if column == 0 else (6, 0), pady=(0, 6) if row == 0 else (6, 0),
        )
        for direction_column in range(2):
            card.columnconfigure(direction_column, weight=1, uniform="direction")
        card.rowconfigure(1, weight=1)
        ttk.Label(card, text=name, style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        joint_state = ttk.Label(card, text="—", style="Hint.TLabel")
        joint_state.grid(row=0, column=1, sticky="e")
        self.joint_states.append(joint_state)

        self.angles[key] = tk.StringVar(self.window, "—")
        ttk.Label(card, textvariable=self.angles[key], style="Angle.TLabel").grid(
            row=1, column=0, columnspan=2, sticky="w",
        )
        scale = tk.Canvas(card, height=10, width=1, background=COLORS["surface"], highlightthickness=0, takefocus=False)
        scale.grid(row=2, column=0, columnspan=2, sticky="ew")
        self.scales.append(scale)
        scale.bind("<Configure>", lambda event: self.draw_joint_scale(index))
        ttk.Label(card, text=f"{minimum}°", style="Range.TLabel").grid(row=3, column=0, sticky="w", pady=(2, 6))
        ttk.Label(card, text=f"{maximum}°", style="Range.TLabel").grid(row=3, column=1, sticky="e", pady=(2, 6))

        for direction_column, direction, sign in ((0, -1, "−"), (1, 1, "+")):
            button = ttk.Button(
                card, text=f"{sign}{JOG_DEGREES}°", command=lambda d=direction: self.jog(index, d), style="Jog.TButton",
            )
            button.grid(
                row=4, column=direction_column, sticky="ew",
                padx=(0, 4) if direction_column == 0 else (4, 0),
            )
            self.jog_buttons.append((index, button))

    def draw_joint_scale(self, index):
        scale = self.scales[index]
        _, _, minimum, maximum = JOINTS[index]
        start, end = 5, max(5, scale.winfo_width() - 5)
        scale.delete("all")
        scale.create_line(start, 5, end, 5, fill=COLORS["border"], width=3, capstyle="round")
        current = self.joint_positions[index]
        if current is None:
            return
        fraction = (min(maximum, max(minimum, current)) - minimum) / (maximum - minimum)
        marker = start + (end - start) * fraction
        scale.create_line(start, 5, marker, 5, fill=COLORS["accent"], width=3, capstyle="round")
        scale.create_oval(marker - 4, 1, marker + 4, 9, fill=COLORS["accent"], outline="")

    def refresh_ports(self):
        ports = tuple(port.device for port in sorted(comports()) if (port.vid, port.pid) == (0x10C4, 0xEA60))
        self.port.configure(values=ports)
        if self.port.get() not in ports:
            self.port.set(ports[0] if len(ports) == 1 else "")
        self.status.set("Select the arm's USB port and click Connect." if ports else
                        "No CP210x port found. Check the USB cable and Silicon Labs driver.")
        self.update_controls()

    def update_controls(self):
        idle = not self.busy and not self.closing
        self.port.configure(state="readonly" if idle and not self.connected else "disabled")
        self.refresh_button.configure(state="normal" if idle and not self.connected else "disabled")
        self.connection_button.configure(
            text="Disconnect" if self.connected else "Connect",
            style="Control.TButton" if self.connected else "Connect.TButton",
            state="normal" if idle and (self.connected or self.port.get()) else "disabled",
        )
        self.read_button.configure(state="normal" if idle and self.connected else "disabled")
        can_enable = idle and self.connected and self.feedback_ok and not all(self.torque_off)
        self.enable_button.configure(state="normal" if can_enable else "disabled")
        for index, button in self.jog_buttons:
            can_jog = can_enable and self.enabled.get() and not self.torque_off[index]
            button.configure(state="normal" if can_jog else "disabled")

        if self.connected:
            link_state, link_tone = f"USB connected · {self.port.get()}", "Ready"
        elif self.busy:
            link_state, link_tone = "Connecting…", "Warning"
        else:
            link_state, link_tone = "USB disconnected", "Neutral"
        self.connection_state.set(link_state)
        self.link_badge.configure(style=f"{link_tone}Badge.TLabel")

        if self.feedback_ok and all(self.torque_off):
            motion_state, motion_tone = "Torque off", "Warning"
        elif self.feedback_ok and self.enabled.get():
            motion_state, motion_tone = ("Enabled", "Ready") if idle else ("Working…", "Warning")
        else:
            motion_state, motion_tone = "Locked", "Neutral"
        self.motion_state.set(motion_state)
        self.motion_badge.configure(style=f"{motion_tone}Badge.TLabel")
        status_tone = "Warning" if self.busy or (self.connected and not can_enable) else link_tone
        self.status_marker.configure(style=f"Status{status_tone}.TLabel")

    def run(self, action, on_success, status):
        self.busy = True
        self.status.set(status)
        self.update_controls()
        future = self.worker.submit(action)

        def finish():
            if not future.done():
                self.window.after(30, finish)
                return
            self.busy = False
            if self.closing:
                self.close()
                return
            try:
                result = future.result()
            except (RoArmError, SerialException, OSError) as exc:
                self.connected = self.arm is not None
                self.enabled.set(False)
                self.feedback_ok = False
                self.clear_pose()
                self.status.set(str(exc))
            else:
                on_success(result)
            self.update_controls()

        self.window.after(30, finish)

    def open_arm(self, port):
        self.arm = RoArm(port)
        try:
            return self.arm.feedback()
        except RoArmNotReady:
            raise
        except Exception:
            self.close_arm()
            raise

    def close_arm(self):
        if self.arm is not None:
            self.arm.close()
            self.arm = None

    def toggle_connection(self):
        if self.connected:
            self.run(self.close_arm, self.disconnected, "Disconnecting…")
        elif port := self.port.get():
            self.run(lambda: self.open_arm(port), self.show_pose, f"Reading arm on {port}…")

    def disconnected(self, _):
        self.connected = self.feedback_ok = False
        self.enabled.set(False)
        self.clear_pose()
        self.status.set("Disconnected.")

    def clear_pose(self):
        for angle in self.angles.values():
            angle.set("—")
        for value in self.telemetry.values():
            value.set("—")
        for index, joint_state in enumerate(self.joint_states):
            joint_state.configure(text="—", style="Hint.TLabel")
            self.joint_positions[index] = None
            self.draw_joint_scale(index)

    def show_pose(self, reading, status=None):
        self.connected = self.feedback_ok = True
        self.torque_off = tuple(reading.get(field) == 0 for field in TORQUE_FIELDS)
        for index, (_, key, _, _) in enumerate(JOINTS):
            position = math.degrees(reading[key])
            self.angles[key].set(f"{position:.1f}°")
            self.joint_positions[index] = position
            torque = reading.get(TORQUE_FIELDS[index])
            if torque == 0:
                label, style = "Torque off", "TorqueOff"
            elif torque == 1:
                label, style = "Torque on", "TorqueReady"
            else:
                label, style = "Torque unknown", "Hint"
            self.joint_states[index].configure(text=label, style=f"{style}.TLabel")
            self.draw_joint_scale(index)
        for axis in "xyz":
            self.telemetry[axis].set(f"{reading[axis]:.1f}")
        voltage = reading.get("v")
        has_voltage = type(voltage) in (int, float) and math.isfinite(voltage)
        self.telemetry["v"].set(f"{voltage / 100:.2f}" if has_voltage else "—")
        status = status or "Pose received."
        if all(self.torque_off):
            self.enabled.set(False)
            status = "Torque is off on all joints. Clear the workspace before restarting the arm, then read the pose again."
        elif any(self.torque_off):
            disabled = ", ".join(joint[0].lower() for joint, off in zip(JOINTS, self.torque_off) if off)
            status = f"{status} Torque is off on {disabled}."
        self.status.set(status)

    def read_pose(self):
        self.run(self.arm.feedback, self.show_pose, "Reading pose…")

    def jog(self, index, direction):
        if self.busy or self.torque_off[index] or not (self.feedback_ok and self.enabled.get()):
            return
        name, key, _, _ = JOINTS[index]

        def show_jog(result):
            reading, target = result
            actual = math.degrees(reading[key])
            self.show_pose(reading, f"{name} target {target:.1f}°. Reported {actual:.1f}°.")

        self.run(lambda: self.arm.jog(index, direction, self.cancel), show_jog, f"Reading and jogging {name.lower()}…")

    def close(self):
        self.closing = True
        self.cancel.set()
        self.update_controls()
        if self.busy:
            return
        self.worker.submit(self.close_arm)
        self.worker.shutdown(wait=False)
        self.window.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", metavar="PORT", help="read the arm's pose once without moving it")
    args = parser.parse_args()
    if not args.probe:
        root = tk.Tk()
        ControlPanel(root)
        root.mainloop()
        return 0

    try:
        arm = RoArm(args.probe)
        try:
            print(json.dumps(arm.feedback()))
        finally:
            arm.close()
    except (RoArmError, SerialException, OSError) as exc:
        parser.exit(1, f"{exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
