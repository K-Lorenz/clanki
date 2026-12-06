"""Editable servo list for the Clanki control panel."""

from dataclasses import dataclass
from tkinter import BooleanVar, Canvas, StringVar, ttk

from motor_bus import COUNTS_PER_TURN, MOTOR_OVERHEAT, Motor


@dataclass(frozen=True)
class MotorListRow:
    address: tuple[str, int]
    motor: Motor
    kind: StringVar
    amount: StringVar
    rpm: StringVar
    armed: BooleanVar
    hold: BooleanVar
    kind_choices: tuple[str, ...]
    mode_switch: tuple[int, str]
    can_arm: bool
    can_change_mode: bool
    can_move: bool
    can_stop: bool
    stale: bool
    active: bool
    message: str = ""


class _MotorLine:
    def __init__(self, parent, row, on_arm, on_kind, on_mode, on_move, on_stop):
        address = row.address
        self.index = None
        self.choices = ()
        self.message_text = None
        self.port = ttk.Label(parent, text=address[0], style="PanelMuted.TLabel")
        self.motor_id = ttk.Label(parent, text=str(address[1]), style="PanelMuted.TLabel")
        self.status = ttk.Label(parent, style="PanelMuted.TLabel")
        self.telemetry = ttk.Label(parent, style="PanelMuted.TLabel")
        self.arm = ttk.Checkbutton(
            parent, style="Motor.TCheckbutton", command=lambda: on_arm(address),
        )
        self.movement = ttk.Frame(parent, style="Panel.TFrame")
        self.kind = ttk.Combobox(self.movement, width=19)
        self.kind.pack(fill="x")
        self.kind.bind("<<ComboboxSelected>>", lambda _: on_kind(address))
        self.mode_target, mode_label = row.mode_switch
        self.mode = ttk.Button(
            self.movement, text=mode_label, command=lambda: on_mode(address, self.mode_target),
        )
        self.mode.pack(anchor="w", pady=(4, 0))
        self.amount = ttk.Entry(parent, width=7)
        self.rpm = ttk.Entry(parent, width=7)
        self.hold = ttk.Checkbutton(parent, style="Motor.TCheckbutton")
        self.start = ttk.Button(
            parent, text="Start", width=6, style="Primary.TButton", command=lambda: on_move(address),
        )
        self.stop = ttk.Button(
            parent, text="Stopp", width=6, style="Stop.TButton", command=lambda: on_stop(address),
        )
        self.detail = ttk.Label(parent, style="PanelMuted.TLabel", wraplength=800)
        self.cells = (
            self.port, self.motor_id, self.status, self.telemetry, self.arm, self.movement,
            self.amount, self.rpm, self.hold, self.start, self.stop,
        )
        self.variables = ()

    def update(self, row, index):
        if self.index != index:
            self.index = index
            for column, cell in enumerate(self.cells):
                cell.grid(row=2 * index + 1, column=column, sticky="ew", padx=(5, 5), pady=(6, 3))
            self.message_text = None
        if self.message_text != row.message:
            self.message_text = row.message
            if row.message:
                self.detail.configure(text=row.message)
                self.detail.grid(row=2 * index + 2, column=2, columnspan=9, sticky="ew", padx=5, pady=(0, 5))
            else:
                self.detail.grid_remove()

        variables = (row.armed, row.kind, row.amount, row.rpm, row.hold)
        if self.variables != variables:
            self.variables = variables
            self.arm.configure(variable=row.armed)
            self.kind.configure(textvariable=row.kind)
            self.amount.configure(textvariable=row.amount)
            self.rpm.configure(textvariable=row.rpm)
            self.hold.configure(variable=row.hold)
        if self.choices != row.kind_choices:
            self.choices = row.kind_choices
            self.kind.configure(values=self.choices)
        mode_target, mode_label = row.mode_switch
        if self.mode_target != mode_target:
            self.mode_target = mode_target
            self.mode.configure(text=mode_label)

        editable = not row.stale and not row.active and bool(row.kind_choices)
        for control, enabled, state in (
            (self.arm, row.can_arm, "normal"),
            (self.kind, editable, "readonly"),
            (self.mode, row.can_change_mode, "normal"),
            (self.amount, editable, "normal"),
            (self.rpm, editable, "normal"),
            (self.hold, editable and row.motor.mode == 0, "normal"),
            (self.start, row.can_move, "normal"),
            (self.stop, row.can_stop, "normal"),
        ):
            desired = state if enabled else "disabled"
            if str(control.cget("state")) != desired:
                control.configure(state=desired)
        self._render_feedback(row)

    def _render_feedback(self, row):
        motor = row.motor
        hot = motor.status & MOTOR_OVERHEAT or (
            motor.temperature_limit is not None and motor.temperature >= motor.temperature_limit
        )
        if row.stale:
            state = "Keine Antwort"
        elif hot:
            state = "Überhitzt"
        elif motor.status:
            state = f"Fehler 0x{motor.status:02X}"
        elif row.active or motor.rpm or (motor.torque and motor.moving):
            state = "In Bewegung"
        elif motor.torque:
            state = "Hält Position"
        else:
            state = "Haltekraft aus"

        if row.stale:
            position, telemetry = "—", "—"
        else:
            fraction = motor.position / COUNTS_PER_TURN
            position = (f"{fraction:+.3f} U übrig" if motor.mode == 3 else f"{fraction * 360:.1f}°")
            telemetry = f"{motor.temperature} °C · {motor.rpm:.1f} U/min\n{motor.voltage:.1f} V · {motor.current:.2f} A"
        color = "#ff9b9f" if not row.stale and (hot or motor.status) else ""
        self.status.configure(text=f"{state}\n{position}".replace(".", ","), foreground=color)
        self.telemetry.configure(text=telemetry.replace(".", ","))

    def destroy(self):
        for cell in (*self.cells, self.detail):
            cell.destroy()


class MotorList(ttk.Frame):
    """Keep row widgets and their command inputs alive across telemetry updates."""

    columns = (
        ("COM-Port", 78), ("Bus-ID", 54), ("Zustand", 105), ("Messwerte", 126),
        ("Freigabe", 64), ("Bewegungsart", 160), ("Wert ±", 64), ("Soll U/min", 80),
        ("Halten", 55), ("Aktionen", 66), ("", 66),
    )

    def __init__(self, parent, *, on_arm, on_kind, on_mode, on_move, on_stop):
        super().__init__(parent, style="Motor.TFrame", padding=(4, 4))
        self._callbacks = (on_arm, on_kind, on_mode, on_move, on_stop)
        self._lines = {}
        self._order = ()
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        background = ttk.Style(self).lookup("Panel.TFrame", "background") or "#182337"
        self._canvas = Canvas(self, height=265, background=background, highlightthickness=0)
        self._canvas.grid(row=0, column=0, sticky="nsew")
        vertical = ttk.Scrollbar(self, orient="vertical", command=self._canvas.yview)
        vertical.grid(row=0, column=1, sticky="ns")
        self._horizontal = ttk.Scrollbar(self, orient="horizontal", command=self._canvas.xview)
        self._horizontal.grid(row=1, column=0, sticky="ew")
        self._canvas.configure(yscrollcommand=vertical.set, xscrollcommand=self._scrollbar_x)

        self._table = ttk.Frame(self._canvas, style="Panel.TFrame")
        self._table_window = self._canvas.create_window(0, 0, window=self._table, anchor="nw")
        for column, (heading, width) in enumerate(self.columns):
            self._table.columnconfigure(column, minsize=width, weight=int(column in (2, 3, 5)))
            if heading:
                label = ttk.Label(self._table, text=heading, style="PanelMuted.TLabel")
                label.grid(row=0, column=column, sticky="w", padx=5, pady=(7, 5))
                self._bind_scroll(label)
        self._empty = ttk.Label(self._table, text="Keine Motoren in der Liste.", style="PanelMuted.TLabel")
        self._empty.grid(row=1, column=0, columnspan=len(self.columns), sticky="w", padx=5, pady=14)
        self._canvas.bind("<Configure>", self._resize_table)
        self._table.bind("<Configure>", self._resize_scroll_region)
        for widget in (self._canvas, self._table, self._empty):
            self._bind_scroll(widget)

    def _resize_table(self, event=None):
        width = max(self._canvas.winfo_width(), self._table.winfo_reqwidth())
        self._canvas.itemconfigure(self._table_window, width=width)
        for line in self._lines.values():
            line.detail.configure(wraplength=max(200, width - 260))
        self._resize_scroll_region()

    def _resize_scroll_region(self, event=None):
        self._canvas.configure(scrollregion=self._canvas.bbox(self._table_window))

    def _scrollbar_x(self, first, last):
        self._horizontal.set(first, last)
        if float(first) == 0 and float(last) == 1:
            self._horizontal.grid_remove()
        else:
            self._horizontal.grid()

    def _bind_scroll(self, widget):
        widget.bind("<MouseWheel>", self._scroll_y, add="+")
        widget.bind("<Shift-MouseWheel>", self._scroll_x, add="+")

    def _scroll_y(self, event):
        self._canvas.yview_scroll(-int(event.delta / 120), "units")
        return "break"

    def _scroll_x(self, event):
        self._canvas.xview_scroll(-int(event.delta / 120), "units")
        return "break"

    def update_rows(self, rows: list[MotorListRow]):
        order = tuple(row.address for row in rows)
        for address in self._lines.keys() - set(order):
            self._lines.pop(address).destroy()
        for index, row in enumerate(rows):
            if row.address not in self._lines:
                line = _MotorLine(self._table, row, *self._callbacks)
                self._lines[row.address] = line
                for widget in (*line.cells, line.kind, line.mode, line.detail):
                    self._bind_scroll(widget)
            self._lines[row.address].update(row, index)
        if rows:
            self._empty.grid_remove()
        else:
            self._empty.grid()
        if self._order != order:
            self._order = order
            self.after_idle(self._resize_table)
