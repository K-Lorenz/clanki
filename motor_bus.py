"""Feetech ST3215 control through a Waveshare USB bus adapter."""

from dataclasses import dataclass
from math import isfinite, sqrt
from time import monotonic

from serial import Serial
from serial.tools.list_ports import comports


BAUD_RATES = (1_000_000, 500_000, 250_000, 128_000, 115_200, 76_800, 57_600, 38_400)
COUNTS_PER_TURN = 4096
MAX_TURNS = 7
MAX_RPM = 45
DEFAULT_RPM = 6
ACCELERATION = 20
SETTLE_SECONDS = 0.2
FEEDBACK_GRACE_SECONDS = 0.6
POSITION_MODE = 0
ROTATION_MODE = 3
ST3215 = 777
MOTOR_OVERHEAT = 0x04


class ServoError(RuntimeError):
    """A servo did not accept a command or return usable feedback."""


class ServoTimeout(ServoError):
    """The servo returned no valid reply before the deadline."""


@dataclass(frozen=True)
class Motor:
    id: int
    model: int
    mode: int
    position: int
    rpm: float
    voltage: float
    temperature: int
    torque: int
    moving: bool
    status: int
    min_position: int
    max_position: int
    phase: int
    resolution: int
    reply_level: int
    current: float = 0.0
    temperature_limit: int | None = None


@dataclass
class Motion:
    id: int
    target: int
    delta: int
    rpm: float
    hold: bool
    mode: int
    earliest_finish: float
    deadline: float
    settled_since: float | None = None
    minimum_voltage: float | None = None
    peak_current: float = 0.0
    last_motor: Motor | None = None
    last_feedback_at: float = 0.0


def enumerate_ports():
    return [port.device for port in sorted(comports())]


def enumerate_waveshare_ports():
    return [
        port.device for port in sorted(comports())
        if (port.vid, port.pid) == (0x1A86, 0x55D3)
        or any(name in (port.description or "").casefold() for name in ("ch343", "waveshare"))
    ]


def _word(data, offset=0):
    return int.from_bytes(data[offset : offset + 2], "little")


def _signed(word):
    return -(word & 0x7FFF) if word & 0x8000 else word


def _encoded(value):
    return (abs(value) | (0x8000 if value < 0 else 0)).to_bytes(2, "little")


def _check_id(servo_id):
    if not isinstance(servo_id, int) or not 0 <= servo_id <= 253:
        raise ValueError("Motor ID must be an integer from 0 to 253.")


class ServoBus:
    """One serial connection. Call methods from a single worker thread."""

    def __init__(self, port, baud=BAUD_RATES[0], *, serial_factory=Serial):
        self._serial = serial_factory(port=port, baudrate=baud, timeout=0.01, write_timeout=0.12)
        self._angle_limits = {}
        self._seen_ids = set()
        self._split_blocks = set()
        self._invalid_replies = 0
        self.last_scan_invalid_replies = 0
        self.last_scan_partial_ids = ()

    def close(self):
        self._serial.close()

    # https://docs.waveshare.com/Servo_Communication_Protocol
    def _exchange(self, servo_id, instruction, data=b"", reply_size=0, timeout=0.055):
        _check_id(servo_id)
        body = bytes((servo_id, len(data) + 2, instruction)) + data
        request = b"\xff\xff" + body + bytes((~sum(body) & 0xFF,))
        self._serial.reset_input_buffer()
        if self._serial.write(request) != len(request):
            raise ServoError("The USB adapter sent an incomplete packet.")
        if reply_size is None:
            return None

        received = bytearray()
        invalid = False
        deadline = monotonic() + timeout
        maximum_length = max(len(data), reply_size) + 2
        while monotonic() < deadline:
            received.extend(self._serial.read(max(1, self._serial.in_waiting)))
            while len(received) >= 4:
                if received[:3] != bytes((255, 255, servo_id)) or not 2 <= received[3] <= maximum_length:
                    invalid = True
                    del received[0]
                    continue
                size = received[3] + 4
                if len(received) < size:
                    break
                frame = bytes(received[:size])
                if sum(frame[2:]) & 0xFF != 0xFF:
                    invalid = True
                    del received[0]
                    continue
                del received[:size]
                if frame == request:
                    continue
                if size == reply_size + 6:
                    return frame[4], frame[5:-1]
                invalid = True
        if invalid or received:
            self._invalid_replies += 1
        return None

    def _read(self, servo_id, address, count):
        for _ in range(4):
            reply = self._exchange(servo_id, 2, bytes((address, count)), count)
            if reply is not None:
                return reply
        raise ServoTimeout(f"ID {servo_id} gave no valid reply for register {address}.")

    def _read_scan_block(self, servo_id, address, count):
        key = (servo_id, address, count)
        if key not in self._split_blocks:
            try:
                return self._read(servo_id, address, count)
            except ServoTimeout:
                if count <= 8:
                    raise
        first_status, first = self._read(servo_id, address, 8)
        second_status, second = self._read(servo_id, address + 8, count - 8)
        self._split_blocks.add(key)
        return first_status | second_status, first + second

    def _write(self, servo_id, address, data, ack):
        reply = self._exchange(servo_id, 3, bytes((address,)) + data, 0 if ack else None)
        if ack and reply is None:
            raise ServoTimeout(f"ID {servo_id} did not acknowledge register {address}.")
        if ack and reply[0]:
            raise ServoError(f"ID {servo_id} reported fault 0x{reply[0]:02X}.")

    def _write_checked(self, servo_id, address, data, ack):
        self._write(servo_id, address, data, ack)
        if self._read(servo_id, address, len(data))[1] != data:
            raise ServoError(f"ID {servo_id} did not store register {address}.")

    def _ping(self, servo_id):
        return self._exchange(servo_id, 1, timeout=0.025) is not None

    def _confirm_address(self, servo_id, attempts):
        for _ in range(attempts):
            reply = self._exchange(servo_id, 2, bytes((5, 1)), 1, timeout=0.025)
            if reply is not None and reply[1] == bytes((servo_id,)):
                return True
        return False

    def probe_motor(self, servo_id, *, check_identity=False, attempts=1):
        """Check one address and return its presence and any validated telemetry."""
        responded = any(self._ping(servo_id) for _ in range(attempts))
        if not responded and check_identity:
            responded = self._confirm_address(servo_id, attempts)
        if not responded:
            return False, None
        self._seen_ids.add(servo_id)
        try:
            return True, self.read_motor(servo_id, split_reads=True)
        except ServoTimeout:
            return True, None

    def scan(self, cancel=None):
        found = {}
        unreadable = []
        invalid_before = self._invalid_replies
        priority = {1, 2, 3} | self._seen_ids
        addresses = sorted(priority) + [servo_id for servo_id in range(254) if servo_id not in priority]
        for servo_id in addresses:
            if cancel is not None and cancel.is_set():
                break
            common = servo_id in priority
            responded, motor = self.probe_motor(servo_id, check_identity=common, attempts=3 if common else 1)
            if motor is not None:
                found[servo_id] = motor
            elif responded:
                unreadable.append(servo_id)

        for servo_id in unreadable:
            if cancel is not None and cancel.is_set():
                break
            try:
                found[servo_id] = self.read_motor(servo_id, split_reads=True)
            except ServoTimeout:
                continue
        self.last_scan_partial_ids = tuple(servo_id for servo_id in unreadable if servo_id not in found)
        self.last_scan_invalid_replies = self._invalid_replies - invalid_before
        return [found[servo_id] for servo_id in sorted(found)]

    # https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation
    def read_motor(self, servo_id, *, split_reads=False):
        def read_block(address, count):
            if split_reads or (servo_id, address, count) in self._split_blocks:
                return self._read_scan_block(servo_id, address, count)
            return self._read(servo_id, address, count)

        settings_status, settings = read_block(3, 16)
        mode_status, mode = read_block(30, 4)
        torque_status, torque = read_block(40, 1)
        feedback_status, feedback = read_block(56, 15)
        phase = settings[15]
        speed_unit = 1 if phase & 4 else 50
        temperature_limit = settings[10]
        return Motor(
            id=servo_id,
            model=_word(settings),
            mode=mode[3],
            position=_signed(_word(feedback)),
            rpm=_signed(_word(feedback, 2)) * speed_unit * 60 / COUNTS_PER_TURN,
            voltage=feedback[6] / 10,
            temperature=feedback[7],
            torque=torque[0],
            moving=bool(feedback[10]),
            status=settings_status | mode_status | torque_status | feedback_status | feedback[9],
            min_position=_word(settings, 6),
            max_position=_word(settings, 8),
            phase=phase,
            resolution=mode[0],
            reply_level=settings[5],
            current=abs(_signed(_word(feedback, 13))) * 0.0065,
            temperature_limit=temperature_limit if 0 < temperature_limit <= 100 else None,
        )

    def _ready(self, servo_id):
        motor = self.read_motor(servo_id)
        if motor.model != ST3215:
            raise ServoError(f"ID {servo_id} reported model {motor.model}. Expected ST3215 (777).")
        if motor.status:
            raise ServoError(f"ID {servo_id} reported fault 0x{motor.status:02X}.")
        if not 5 <= motor.voltage <= 8.4:
            raise ServoError(f"ID {servo_id} reports {motor.voltage:g} V. The C044 accepts 5.0–8.4 V.")
        if (motor.torque and motor.moving) or motor.rpm or motor.torque not in (0, 1):
            raise ServoError(f"ID {servo_id} must be stationary and in a normal torque state.")
        return motor

    def _goal(self, motor, target, speed):
        # Official WritePosEx layout: acceleration, target, reserved time, speed.
        data = bytes((ACCELERATION,)) + _encoded(target) + bytes(2) + _encoded(speed)
        try:
            self._write(motor.id, 41, data, motor.reply_level != 0)
        except ServoTimeout:
            # The same relative target could be left over from an earlier move.
            if motor.mode != POSITION_MODE:
                raise
        goal = self._read(motor.id, 42, 6)[1]
        if _signed(_word(goal)) != target or _word(goal, 4) != speed:
            raise ServoError(f"ID {motor.id} did not report the requested target.")

    def _enable_torque(self, motor):
        if not self._read(motor.id, 40, 1)[1][0]:
            try:
                self._write(motor.id, 40, b"\x01", motor.reply_level != 0)
            except ServoTimeout:
                pass
            if self._read(motor.id, 40, 1)[1] != b"\x01":
                raise ServoError(f"ID {motor.id} did not confirm torque on.")

    def _release(self, servo_id):
        for _ in range(2):
            self._write(servo_id, 40, b"\x00", False)
            try:
                if self._read(servo_id, 40, 1)[1] == b"\x00":
                    return
            except ServoTimeout:
                continue
        raise ServoError(f"ID {servo_id} did not confirm torque off.")

    def _release_after_error(self, servo_id, error):
        try:
            self._release(servo_id)
        except (OSError, ServoError) as stop_error:
            raise ServoError(
                f"{error} Torque-off could not be verified for ID {servo_id}. Use the power cutoff."
            ) from stop_error

    def start_move(self, id, kind, value, rpm, hold=False):
        motor = self._ready(id)
        if motor.resolution != 1:
            raise ServoError(f"ID {id} needs standard encoder resolution for degree and turn commands.")
        if not isfinite(value) or not isfinite(rpm) or not 0 < rpm <= MAX_RPM:
            raise ValueError(f"Enter a finite target and a speed above 0 up to {MAX_RPM} RPM.")
        if kind == "angle" and not 0 <= value <= 360:
            raise ValueError("An absolute angle must be between 0 and 360 degrees.")
        if kind == "turns" and abs(value) > MAX_TURNS:
            raise ValueError(f"The firmware allows up to {MAX_TURNS} turns per relative move.")
        if kind == "degrees" and abs(value) > 360 * MAX_TURNS:
            raise ValueError(f"The firmware allows up to {360 * MAX_TURNS} degrees per relative move.")

        if kind == "angle":
            target = min(COUNTS_PER_TURN - 1, round(value * COUNTS_PER_TURN / 360))
            delta = target - motor.position
        elif kind in ("degrees", "turns"):
            delta = round(value * COUNTS_PER_TURN / (360 if kind == "degrees" else 1))
            if not delta:
                raise ValueError("The relative movement must be at least one encoder count.")
            target = motor.position + delta if motor.mode == POSITION_MODE else delta
        else:
            raise ValueError("Choose absolute angle, relative degrees, or relative turns.")

        if motor.mode == POSITION_MODE:
            if kind == "turns":
                raise ServoError(f"Set ID {id} to rotation mode for a turn command.")
            low, high = motor.min_position, motor.max_position
            if not 0 <= low < high < COUNTS_PER_TURN:
                raise ServoError(f"ID {id} needs valid single-turn angle limits.")
            if not (low <= motor.position <= high and low <= target <= high):
                raise ServoError(f"ID {id} angle limits are {low * 360 / 4096:.1f}° to {high * 360 / 4096:.1f}°.")
        elif motor.mode == ROTATION_MODE:
            if kind == "angle":
                raise ServoError(f"Set ID {id} to angle mode for an absolute angle.")
            if motor.min_position or motor.max_position:
                raise ServoError(f"ID {id} needs both firmware angle limits set to 0 in rotation mode.")
        else:
            raise ServoError(f"Set ID {id} to angle or rotation mode first.")

        speed_unit = 1 if motor.phase & 4 else 50
        speed = round(rpm * COUNTS_PER_TURN / (60 * speed_unit))
        if not speed:
            raise ValueError(f"ID {id} needs at least {speed_unit * 60 / COUNTS_PER_TURN:.3f} RPM.")
        actual_rpm = speed * speed_unit * 60 / COUNTS_PER_TURN
        if delta:
            try:
                if motor.mode == ROTATION_MODE and not motor.torque:
                    # A zero-step target clears any stale relative move before enabling torque.
                    self._goal(motor, 0, speed)
                    self._enable_torque(motor)
                self._goal(motor, target, speed)
                self._enable_torque(motor)
            except (OSError, ServoError) as error:
                # The command may have arrived even when its reply is lost. Never resend it.
                self._release_after_error(id, error)
                raise

        counts_per_second = speed * speed_unit
        duration = abs(delta) / counts_per_second
        counts_per_second_squared = ACCELERATION * 100
        time_to_speed = counts_per_second / counts_per_second_squared
        if duration < time_to_speed:
            ramp_duration = 2 * sqrt(abs(delta) / counts_per_second_squared)
        else:
            ramp_duration = duration + time_to_speed
        now = monotonic()
        return Motion(
            id, target, delta, actual_rpm, hold, motor.mode,
            now + max(0.1, duration * 0.8 - 0.1),
            now + ramp_duration * 1.8 + 3,
            last_motor=motor, last_feedback_at=now,
        )

    def poll(self, motion):
        try:
            try:
                motor = self.read_motor(motion.id)
            except ServoTimeout as error:
                motion.settled_since = None
                now = monotonic()
                if (motion.last_motor is not None
                        and now - motion.last_feedback_at < FEEDBACK_GRACE_SECONDS
                        and now < motion.deadline):
                    return motion.last_motor, False
                raise ServoError(f"ID {motion.id} lost live feedback, so its move was stopped. {error}") from error
            now = monotonic()
            motion.last_motor = motor
            motion.last_feedback_at = now
            if not motion.delta:
                return motor, True
            if motion.minimum_voltage is None or motor.voltage < motion.minimum_voltage:
                motion.minimum_voltage = motor.voltage
            motion.peak_current = max(motion.peak_current, motor.current)
            feedback = (
                f"{motor.voltage:g} V, {motion.minimum_voltage:g} V minimum, "
                f"{motor.current:.2f} A, {motion.peak_current:.2f} A peak"
            )
            if motor.status:
                raise ServoError(f"ID {motion.id} reported fault 0x{motor.status:02X} during the move ({feedback}).")
            if motor.mode != motion.mode:
                raise ServoError(f"ID {motion.id} changed operating mode during the move ({feedback}).")
            if not 5 <= motor.voltage <= 8.4:
                raise ServoError(f"ID {motion.id} reported voltage outside its operating range ({feedback}).")
            if motor.torque != 1:
                raise ServoError(f"ID {motion.id} lost drive torque before the move completed ({feedback}).")
            error = motor.position - motion.target if motion.mode == POSITION_MODE else motor.position
            if abs(error) <= 8 and not motor.moving and not motor.rpm and now >= motion.earliest_finish:
                if motion.settled_since is None:
                    motion.settled_since = now
                elif now >= motion.settled_since + SETTLE_SECONDS:
                    if not motion.hold:
                        motor = self.stop(motion.id)
                    return motor, True
            else:
                motion.settled_since = None
            if now >= motion.deadline:
                remaining = abs(error) * 360 / COUNTS_PER_TURN
                raise ServoError(
                    f"ID {motion.id} timed out {remaining:.1f}° from the target "
                    f"({motion.minimum_voltage:g} V minimum, {motion.peak_current:.2f} A peak sampled)."
                )
            return motor, False
        except (OSError, ServoError) as error:
            self._release_after_error(motion.id, error)
            raise

    def stop(self, id):
        self._release(id)
        return self.read_motor(id)

    def _mode_registers(self, servo_id, mode, limits, ack):
        positions = _encoded(limits[0]) + _encoded(limits[1])
        if mode == ROTATION_MODE:
            self._write_checked(servo_id, 33, bytes((mode,)), ack)
            self._write_checked(servo_id, 9, positions, ack)
        else:
            self._write_checked(servo_id, 9, positions, ack)
            self._write_checked(servo_id, 33, bytes((mode,)), ack)

    def set_mode(self, id, mode, angle_limits=None):
        if mode not in (POSITION_MODE, ROTATION_MODE):
            raise ValueError("Choose angle mode (0) or rotation mode (3).")
        motor = self._ready(id)
        original_limits = (motor.min_position, motor.max_position)
        if motor.mode == POSITION_MODE and 0 <= original_limits[0] < original_limits[1] < COUNTS_PER_TURN:
            self._angle_limits[id] = original_limits
        if mode == ROTATION_MODE:
            limits = (0, 0)
        else:
            limits = angle_limits or self._angle_limits.get(id, (0, COUNTS_PER_TURN - 1))
            if not 0 <= limits[0] < limits[1] < COUNTS_PER_TURN:
                raise ValueError("Angle limits must increase within the range of 0–4095 counts.")
        if (mode, limits) == (motor.mode, original_limits):
            return motor
        ack = motor.reply_level != 0
        self._release(id)
        try:
            self._write_checked(id, 55, b"\x00", ack)
            try:
                self._mode_registers(id, mode, limits, ack)
            except (OSError, ServoError) as error:
                try:
                    self._mode_registers(id, motor.mode, original_limits, ack)
                except (OSError, ServoError) as restore_error:
                    raise ServoError(f"{error} Could not restore the former mode and limits.") from restore_error
                raise
        finally:
            self._write_checked(id, 55, b"\x01", ack)
        return self.read_motor(id)

    def change_id(self, id, new_id):
        _check_id(new_id)
        motor = self._ready(id)
        if new_id == id:
            return motor
        if self._ping(new_id):
            raise ServoError(f"ID {new_id} already replied on this bus.")
        ack = motor.reply_level != 0
        self._release(id)
        active_id = id
        try:
            self._write_checked(id, 55, b"\x00", ack)
            # Firmware may reply with either address. Identify it by reading the new ID.
            try:
                self._write(id, 5, bytes((new_id,)), False)
            finally:
                if self._read(new_id, 5, 1)[1] != bytes((new_id,)):
                    raise ServoError(f"The new ID {new_id} could not be confirmed. Scan before trying again.")
                active_id = new_id
        finally:
            self._write_checked(active_id, 55, b"\x01", ack)
        if id in self._angle_limits:
            self._angle_limits[new_id] = self._angle_limits.pop(id)
        return self.read_motor(new_id)
