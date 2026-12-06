from itertools import count
import struct
import unittest
from unittest.mock import patch

from serial.tools.list_ports_common import ListPortInfo

from motor_bus import (
    ACCELERATION, FEEDBACK_GRACE_SECONDS, MOTOR_OVERHEAT, SETTLE_SECONDS, ServoBus,
    enumerate_waveshare_ports,
)


def word(number):
    return struct.pack("<H", number)


class PortEnumerationTests(unittest.TestCase):
    def test_selects_waveshare_candidates_by_usb_signature_or_chip_description(self):
        usb_match = ListPortInfo("COM8")
        usb_match.vid, usb_match.pid = 0x1A86, 0x55D3
        usb_match.description = "USB serial device"
        description_match = ListPortInfo("COM11")
        description_match.description = "USB-Enhanced-SERIAL ch343"
        other_serial = ListPortInfo("COM7")
        other_serial.vid, other_serial.pid = 0x1A86, 0x7523
        other_serial.description = "USB-SERIAL CH340"

        with patch("motor_bus.comports", return_value=[description_match, other_serial, usb_match]):
            self.assertCountEqual(enumerate_waveshare_ports(), ["COM8", "COM11"])


class FakeSerial:
    def __init__(self):
        memory = bytearray(80)
        memory[3:5] = word(777)
        memory[5] = 1
        memory[8] = 1
        memory[11:13] = word(4095)
        memory[18] = 4
        memory[30] = 1
        memory[40] = 1
        memory[55] = 1
        memory[56:58] = word(1000)
        memory[62:64] = bytes((74, 25))
        self.motors = {1: memory}
        self.received = bytearray()
        self.requests = []
        self.writes = []
        self.echo = True
        self.drop_move_ack = False
        self.drop_unlock_ack = False
        self.corrupt_feedback_reply = False
        self.corrupt_long_read = False
        self.ignore_move_speed = False
        self.corrupt_replies = {}

    @property
    def in_waiting(self):
        return len(self.received)

    def reset_input_buffer(self):
        self.received.clear()

    def read(self, size=1):
        data = bytes(self.received[:size])
        del self.received[:size]
        return data

    def write(self, packet):
        packet = bytes(packet)
        if packet[:2] != b"\xff\xff" or packet[3] != len(packet) - 4:
            raise AssertionError(f"Malformed request: {packet.hex()}")
        if (sum(packet[2:]) & 255) != 255:
            raise AssertionError(f"Incorrect checksum: {packet.hex()}")
        if self.echo:
            self.received.extend(packet)
        servo_id, instruction = packet[2], packet[4]
        request = (servo_id, instruction, packet[5] if instruction in (2, 3) else None)
        self.requests.append(request)
        if servo_id not in self.motors:
            return len(packet)

        memory = self.motors[servo_id]
        payload = b""
        if instruction == 2:
            address, count = packet[5:7]
            payload = bytes(memory[address:address + count])
        elif instruction == 3:
            address, *data = packet[5:-1]
            data = bytes(data)
            self.writes.append((servo_id, address, data))
            if self.ignore_move_speed and address == 41:
                memory[address:46] = data[:5]
            else:
                memory[address:address + len(data)] = data
            if address == 5:
                self.motors[data[0]] = self.motors.pop(servo_id)
            if not memory[8] or (self.drop_move_ack and address == 41):
                return len(packet)
            if self.drop_unlock_ack and address == 55 and data == b"\x00":
                return len(packet)
        elif instruction != 1:
            raise AssertionError(f"Unexpected instruction: {instruction}")

        response = bytes((servo_id, len(payload) + 2, 0)) + payload
        checksum = 255 - (sum(response) & 255)
        corrupt_response = self.corrupt_feedback_reply and request[1:] == (2, 56)
        if self.corrupt_long_read and instruction == 2 and len(payload) > 8:
            corrupt_response = True
        if self.corrupt_replies.get(request, 0):
            self.corrupt_replies[request] -= 1
            corrupt_response = True
        if corrupt_response:
            checksum ^= 1
        self.received.extend(b"\xff\xff" + response + bytes((checksum,)))
        return len(packet)

    def flush(self):
        pass

    def close(self):
        pass


class MotorBusTests(unittest.TestCase):
    def setUp(self):
        self.transport = FakeSerial()
        self.bus = ServoBus("fake", 1_000_000, serial_factory=lambda *args, **kwargs: self.transport)
        self.addCleanup(self.bus.close)

    @property
    def memory(self):
        return self.transport.motors[1]

    def test_reads_feedback_through_local_echo(self):
        self.memory[56:58] = word(0x8002)
        self.memory[69:71] = word(0x8000 | 200)
        motor = self.bus.read_motor(1)

        self.assertEqual((motor.id, motor.model, motor.position), (1, 777, -2))
        self.assertAlmostEqual(motor.voltage, 7.4)
        self.assertAlmostEqual(abs(motor.current), 1.3)
        self.assertEqual(self.transport.writes, [])

    def test_reads_temperature_limit_and_overheat_status_separately(self):
        self.memory[13] = 65
        self.memory[63] = 67
        self.memory[65] = MOTOR_OVERHEAT

        motor = self.bus.read_motor(1)

        self.assertEqual(motor.temperature, 67)
        self.assertEqual(motor.temperature_limit, 65)
        self.assertEqual(motor.status, 0x04)
        self.assertEqual(self.transport.writes, [])

    def test_scan_revisits_corrupt_replies_and_keeps_both_motors(self):
        second_motor = self.memory.copy()
        second_motor[5] = 2
        self.transport.motors[2] = second_motor
        self.transport.corrupt_replies = {(2, 1, None): 1, (1, 2, 3): 4}
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            motors = self.bus.scan()

        self.assertEqual({motor.id for motor in motors}, {1, 2})
        self.assertEqual(self.transport.writes, [])
        self.assertGreater(self.transport.requests.count((2, 1, None)), 1)
        self.assertGreater(self.transport.requests.count((1, 2, 3)), 4)
        self.assertLessEqual(self.transport.requests.count((253, 1, None)), 1)

    def test_scan_recovers_telemetry_when_long_replies_are_corrupt(self):
        self.transport.corrupt_long_read = True
        self.memory[13] = 65
        self.memory[69:71] = word(200)
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            motors = self.bus.scan()

        self.assertEqual(len(motors), 1)
        self.assertEqual((motors[0].id, motors[0].model, motors[0].temperature_limit), (1, 777, 65))
        self.assertAlmostEqual(motors[0].current, 1.3)
        self.assertGreater(self.bus.last_scan_invalid_replies, 0)
        self.assertEqual(self.bus.last_scan_partial_ids, ())
        self.assertEqual(self.transport.writes, [])

    def test_scan_keeps_ping_identity_when_telemetry_cannot_be_read(self):
        self.transport.corrupt_feedback_reply = True
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            motors = self.bus.scan()

        self.assertEqual(motors, [])
        self.assertEqual(self.bus.last_scan_partial_ids, (1,))
        self.assertGreater(self.bus.last_scan_invalid_replies, 0)
        self.assertEqual(self.transport.writes, [])

    def test_scan_uses_short_id_read_when_priority_ping_replies_are_corrupt(self):
        self.transport.corrupt_replies[(1, 1, None)] = 20
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            motors = self.bus.scan()

        self.assertEqual([motor.id for motor in motors], [1])
        self.assertIn((1, 2, 5), self.transport.requests)
        self.assertGreater(self.bus.last_scan_invalid_replies, 0)
        self.assertEqual(self.transport.writes, [])

    def test_scan_does_not_count_an_exact_local_echo_as_a_bad_reply(self):
        self.transport.motors.clear()
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            motors = self.bus.scan()

        self.assertEqual(motors, [])
        self.assertEqual(self.bus.last_scan_invalid_replies, 0)
        self.assertEqual(self.bus.last_scan_partial_ids, ())
        self.assertEqual(self.transport.writes, [])

    def test_probe_finds_a_motor_that_powers_on_after_initial_silence(self):
        powered_off = self.transport.motors.pop(1)
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            self.assertEqual(self.bus.probe_motor(1, check_identity=True), (False, None))
            self.transport.motors[1] = powered_off
            present, motor = self.bus.probe_motor(1, check_identity=True)

        self.assertTrue(present)
        self.assertEqual((motor.id, motor.model), (1, 777))
        self.assertEqual(self.transport.writes, [])

    def test_probe_preserves_present_identity_when_telemetry_is_still_unreadable(self):
        self.transport.corrupt_feedback_reply = True
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            present, motor = self.bus.probe_motor(1)

        self.assertTrue(present)
        self.assertIsNone(motor)
        self.assertEqual(self.transport.writes, [])

    def test_probe_can_confirm_id_with_exact_register_read_after_failed_ping(self):
        self.transport.corrupt_replies[(1, 1, None)] = 20
        ticks = count()

        with patch("motor_bus.monotonic", side_effect=lambda: next(ticks) * 0.005):
            self.assertEqual(self.bus.probe_motor(1), (False, None))
            self.assertNotIn((1, 2, 5), self.transport.requests)
            self.memory[5] = 2
            self.assertEqual(self.bus.probe_motor(1, check_identity=True), (False, None))
            self.memory[5] = 1
            present, motor = self.bus.probe_motor(1, check_identity=True)

        self.assertTrue(present)
        self.assertEqual(motor.id, 1)
        self.assertIn((1, 2, 5), self.transport.requests)
        self.assertEqual(self.transport.writes, [])

    def test_position_respects_angle_limits(self):
        self.memory[9:11] = word(500)
        self.memory[11:13] = word(2500)

        with self.assertRaises((RuntimeError, ValueError)):
            self.bus.start_move(1, "angle", 270, 5)

        self.assertEqual(self.transport.writes, [])
        motion = self.bus.start_move(1, "angle", 90, 5)
        self.assertEqual(motion.target, 1024)
        self.assertEqual(self.memory[42:44], word(1024))
        self.assertEqual(self.memory[46:48], word(341))

    def test_relative_turn_is_encoded_as_one_signed_target(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)

        motion = self.bus.start_move(1, "turns", -1.5, 5)

        self.assertEqual(motion.delta, -6144)
        self.assertEqual(self.memory[42:44], word(0x8000 | 6144))
        self.assertEqual(len([write for write in self.transport.writes if write[1] == 41]), 1)

    def test_relative_turn_clears_previous_goal_before_enabling_torque(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[40] = 0
        self.memory[42:44] = word(6144)
        self.memory[56:58] = word(0)

        self.bus.start_move(1, "turns", 1, 5)

        self.assertEqual(
            self.transport.writes,
            [
                (1, 41, bytes((ACCELERATION,)) + word(0) + word(0) + word(341)),
                (1, 40, b"\x01"),
                (1, 41, bytes((ACCELERATION,)) + word(4096) + word(0) + word(341)),
            ],
        )

    def test_completed_turn_releases_or_holds_as_requested(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)

        for hold in (False, True):
            with self.subTest(hold=hold):
                self.memory[40] = 1
                motion = self.bus.start_move(1, "turns", 1, 5, hold=hold)
                self.memory[56:58] = word(0)
                self.memory[66] = 0
                with patch("motor_bus.monotonic", return_value=motion.earliest_finish):
                    _, finished = self.bus.poll(motion)
                    self.assertFalse(finished)
                    self.assertEqual(self.memory[40], 1)

                finish_time = motion.earliest_finish + SETTLE_SECONDS + 0.01
                with patch("motor_bus.monotonic", return_value=finish_time):
                    motor, finished = self.bus.poll(motion)

                self.assertTrue(finished)
                self.assertEqual(motor.torque, int(hold))

    def test_mid_turn_pauses_do_not_release_or_resend_the_goal(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)
        motion = self.bus.start_move(1, "turns", 1, 5)
        original_writes = self.transport.writes.copy()

        for sample, (remaining, speed) in enumerate(((2500, 330), (1700, 0), (600, 330), (80, 0))):
            self.memory[56:58] = word(remaining)
            self.memory[58:60] = word(speed)
            self.memory[66] = bool(speed)
            timestamp = motion.earliest_finish + sample * SETTLE_SECONDS
            with patch("motor_bus.monotonic", return_value=timestamp):
                _, finished = self.bus.poll(motion)
            self.assertFalse(finished)
            self.assertEqual(self.memory[40], 1)
            self.assertEqual(self.transport.writes, original_writes)

    def test_near_target_flicker_restarts_the_settling_interval(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)
        motion = self.bus.start_move(1, "turns", 1, 5)
        original_writes = self.transport.writes.copy()

        for interval, speed in ((0, 0), (0.75, 12), (1.25, 0), (2, 0)):
            self.memory[58:60] = word(speed)
            self.memory[66] = bool(speed)
            timestamp = motion.earliest_finish + interval * SETTLE_SECONDS
            with patch("motor_bus.monotonic", return_value=timestamp):
                _, finished = self.bus.poll(motion)
            self.assertFalse(finished)
            self.assertEqual(self.transport.writes, original_writes)

        finish_time = motion.earliest_finish + 2.5 * SETTLE_SECONDS
        with patch("motor_bus.monotonic", return_value=finish_time):
            motor, finished = self.bus.poll(motion)
        self.assertTrue(finished)
        self.assertEqual(motor.torque, 0)
        self.assertEqual(self.transport.writes, [*original_writes, (1, 40, b"\x00")])

    def test_torque_loss_during_motion_releases_and_reports_supply_history(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)
        motion = self.bus.start_move(1, "turns", 1, 5)
        original_writes = self.transport.writes.copy()

        self.memory[56:58] = word(1024)
        self.memory[62] = 65
        self.memory[66] = 1
        self.memory[69:71] = word(0x8000 | 200)
        _, finished = self.bus.poll(motion)
        self.assertFalse(finished)

        self.memory[40] = 0
        self.memory[62] = 74
        self.memory[66] = 0
        self.memory[69:71] = word(20)
        with self.assertRaises(RuntimeError) as error:
            self.bus.poll(motion)

        text = str(error.exception)
        self.assertIn("torque", text.lower())
        self.assertRegex(text, r"6\.50*\s*V")
        self.assertRegex(text, r"1\.30*\s*A")
        self.assertEqual(self.transport.writes, [*original_writes, (1, 40, b"\x00")])

    def test_bad_feedback_is_tolerated_briefly_but_releases_if_it_persists(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)
        motion = self.bus.start_move(1, "turns", 1, 5)
        original_writes = self.transport.writes.copy()
        timestamp = motion.earliest_finish

        def advancing_clock():
            nonlocal timestamp
            timestamp += 0.001
            return timestamp

        with patch("motor_bus.monotonic", side_effect=advancing_clock):
            self.memory[56:58] = word(1024)
            last_good, finished = self.bus.poll(motion)
            self.assertFalse(finished)

            self.transport.corrupt_feedback_reply = True
            self.memory[56:58] = word(700)
            motor, finished = self.bus.poll(motion)
            self.assertFalse(finished)
            self.assertEqual(motor, last_good)
            self.assertEqual(self.transport.writes, original_writes)

            self.transport.corrupt_feedback_reply = False
            motor, finished = self.bus.poll(motion)
            self.assertFalse(finished)
            self.assertEqual(motor.position, 700)
            self.assertEqual(self.transport.writes, original_writes)

            self.transport.corrupt_feedback_reply = True
            timestamp += FEEDBACK_GRACE_SECONDS + 0.01
            with self.assertRaises(RuntimeError):
                self.bus.poll(motion)

        self.assertEqual(self.transport.writes, [*original_writes, (1, 40, b"\x00")])

    def test_daisy_chained_motors_keep_independent_modes_speeds_and_stop(self):
        second_motor = self.memory.copy()
        second_motor[5] = 2
        second_motor[11:13] = word(0)
        second_motor[33] = 3
        second_motor[56:58] = word(0)
        self.transport.motors[2] = second_motor

        first_move = self.bus.start_move(1, "angle", 90, 5)
        self.memory[66] = 1
        second_move = self.bus.start_move(2, "turns", -0.5, 10)
        second_motor[56:58] = word(0x8000 | 1024)
        second_motor[66] = 1

        self.assertEqual((first_move.mode, second_move.mode), (0, 3))
        self.assertEqual(self.memory[42:44], word(1024))
        self.assertEqual(self.memory[46:48], word(341))
        self.assertEqual(second_motor[42:44], word(0x8000 | 2048))
        self.assertEqual(second_motor[46:48], word(683))
        self.assertFalse(self.bus.poll(first_move)[1])
        self.assertFalse(self.bus.poll(second_move)[1])

        self.bus.stop(1)

        self.assertEqual((self.memory[40], second_motor[40]), (0, 1))
        self.assertFalse(self.bus.poll(second_move)[1])
        self.assertEqual(
            [(servo_id, address) for servo_id, address, _ in self.transport.writes],
            [(1, 41), (2, 41), (1, 40)],
        )

    def test_lost_relative_move_ack_does_not_send_the_move_twice(self):
        self.memory[11:13] = word(0)
        self.memory[33] = 3
        self.memory[56:58] = word(0)
        self.transport.drop_move_ack = True

        with self.assertRaises((OSError, RuntimeError)):
            self.bus.start_move(1, "turns", 1, 5)

        self.assertEqual(len([write for write in self.transport.writes if write[1] == 41]), 1)
        self.assertEqual(self.memory[40], 0)

    def test_lost_angle_move_ack_can_be_confirmed_without_repeating_the_goal(self):
        self.transport.drop_move_ack = True

        motion = self.bus.start_move(1, "angle", 90, 5)

        self.assertEqual(motion.target, 1024)
        self.assertEqual(self.transport.writes, [
            (1, 41, bytes((ACCELERATION,)) + word(1024) + word(0) + word(341)),
        ])
        self.assertEqual(self.memory[40], 1)

    def test_lost_angle_move_ack_requires_matching_speed_as_well_as_position(self):
        self.transport.drop_move_ack = True
        self.transport.ignore_move_speed = True

        with self.assertRaises(RuntimeError):
            self.bus.start_move(1, "angle", 90, 5)

        self.assertEqual(self.transport.writes, [
            (1, 41, bytes((ACCELERATION,)) + word(1024) + word(0) + word(341)),
            (1, 40, b"\x00"),
        ])

    def test_returning_to_angle_mode_restores_the_original_limits(self):
        self.memory[9:11] = word(277)
        self.memory[11:13] = word(3802)

        turns = self.bus.set_mode(1, 3)
        angle = self.bus.set_mode(1, 0)

        self.assertEqual((turns.mode, turns.min_position, turns.max_position, turns.torque),
                         (3, 0, 0, 0))
        self.assertEqual((angle.mode, angle.min_position, angle.max_position, angle.torque),
                         (0, 277, 3802, 0))

    def test_change_id_rejects_an_occupied_address(self):
        second_motor = self.memory.copy()
        second_motor[5] = 2
        self.transport.motors[2] = second_motor

        with self.assertRaises((RuntimeError, ValueError)):
            self.bus.change_id(1, 2)

        self.assertEqual(self.transport.writes, [])

    def test_change_id_validates_and_relocks_the_new_address(self):
        new_motor = self.bus.change_id(1, 5)

        self.assertEqual(new_motor.id, 5)
        self.assertNotIn(1, self.transport.motors)
        self.assertEqual(self.transport.motors[5][55], 1)
        self.assertEqual(self.transport.writes[-1], (5, 55, b"\x01"))

    def test_setup_relocks_after_losing_the_unlock_ack(self):
        self.transport.drop_unlock_ack = True

        for action in (self.bus.set_mode, self.bus.change_id):
            with self.subTest(action=action.__name__):
                with self.assertRaisesRegex(RuntimeError, "did not acknowledge register 55"):
                    action(1, 3)

                self.assertEqual(self.memory[55], 1)
                self.assertEqual(self.transport.writes[-2:], [
                    (1, 55, b"\x00"), (1, 55, b"\x01"),
                ])


if __name__ == "__main__":
    unittest.main()
