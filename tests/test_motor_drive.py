from dataclasses import replace
from unittest import TestCase

from motor_bus import COUNTS_PER_TURN, Motor
from motor_drive import (
    DriveAssignment,
    DriveCommand,
    DriveMode,
    DriveRole,
    DriveSetup,
    drive_commands,
    required_assignments,
    validate_setup,
)


LEFT = DriveAssignment(("COM7", 1), DriveRole.LEFT, False)
RIGHT = DriveAssignment(("COM9", 1), DriveRole.RIGHT, True)
STEERING = DriveAssignment(("COM11", 1), DriveRole.STEERING, False)


def setup(mode=DriveMode.DRIVE, assignments=(LEFT, RIGHT, STEERING)):
    return DriveSetup(mode, assignments, 6, 180, 40, 10)


def feedback(motor_id=1, **changes):
    motor = Motor(
        id=motor_id, model=777, mode=3, position=0, rpm=0, voltage=7.4,
        temperature=28, torque=0, moving=False, status=0, min_position=0,
        max_position=0, phase=4, resolution=1, reply_level=1, temperature_limit=80,
    )
    return replace(motor, **changes)


def steering_feedback(low=0, high=360):
    return feedback(
        mode=0, position=COUNTS_PER_TURN // 2, min_position=round(low * COUNTS_PER_TURN / 360),
        max_position=min(COUNTS_PER_TURN - 1, round(high * COUNTS_PER_TURN / 360)),
    )


class DriveMixingTests(TestCase):
    def test_drive_routes_forward_and_reverse_with_per_wheel_inversion(self):
        config = setup()
        self.assertEqual(drive_commands(config, 1, 0, center_steering=False), {
            LEFT.address: DriveCommand("turns", 1, 6, False),
            RIGHT.address: DriveCommand("turns", -1, 6, False),
        })
        self.assertEqual(drive_commands(config, -1, 1, center_steering=False), {
            LEFT.address: DriveCommand("turns", -1, 6, False),
            RIGHT.address: DriveCommand("turns", 1, 6, False),
            STEERING.address: DriveCommand("angle", 190, 6, True),
        })

    def test_differential_stops_the_inner_side_without_a_steering_servo(self):
        other_right = DriveAssignment(("COM9", 2), DriveRole.RIGHT, False)
        config = setup(assignments=(LEFT, RIGHT, other_right))
        self.assertEqual(drive_commands(config, 1, 1, center_steering=True), {
            LEFT.address: DriveCommand("turns", 1, 6, False),
        })
        self.assertEqual(drive_commands(config, -1, -1, center_steering=True), {
            RIGHT.address: DriveCommand("turns", 1, 6, False),
            other_right.address: DriveCommand("turns", -1, 6, False),
        })

    def test_pivot_uses_opposite_sides_and_ignores_throttle_and_steering(self):
        opposite = replace(RIGHT, reversed=False)
        config = setup(DriveMode.TURN, (LEFT, opposite, STEERING))
        self.assertEqual(required_assignments(config), (LEFT, opposite))
        for turn in (-1, 1):
            with self.subTest(turn=turn):
                self.assertEqual(drive_commands(config, -1, turn, center_steering=True), {
                    LEFT.address: DriveCommand("turns", turn, 6, False),
                    opposite.address: DriveCommand("turns", -turn, 6, False),
                })
        self.assertEqual(drive_commands(config, 1, 0, center_steering=True), {})

    def test_inverted_steering_keeps_its_physical_left_and_right_extents(self):
        inverted = replace(STEERING, reversed=True)
        config = setup(DriveMode.STEER, (LEFT, RIGHT, inverted))
        self.assertEqual(required_assignments(config), (inverted,))
        for turn, angle in ((-1, 220), (0, 180), (1, 170)):
            with self.subTest(turn=turn):
                self.assertEqual(drive_commands(config, 1, turn, center_steering=True), {
                    STEERING.address: DriveCommand("angle", angle, 6, True),
                })
        self.assertEqual(drive_commands(config, 1, 0, center_steering=False), {})


class DriveValidationTests(TestCase):
    def test_role_requirements_and_bad_addresses(self):
        cases = (
            (setup(assignments=()), "Antriebsmotor"),
            (setup(DriveMode.TURN, (LEFT,)), "linkes und ein rechtes"),
            (setup(DriveMode.STEER, (LEFT,)), "Lenkservo"),
            (setup(assignments=(LEFT, replace(RIGHT, address=("com7", 1)))), "mehrfach"),
            (setup(assignments=(replace(LEFT, address=("", 1)),)), "COM-Port"),
            (setup(assignments=(replace(LEFT, address=()),)), "COM-Port"),
            (setup(assignments=(LEFT, STEERING, replace(STEERING, address=("COM11", 2)))), "Nur einen"),
        )
        for config, reason in cases:
            with self.subTest(config=config), self.assertRaisesRegex(ValueError, reason):
                validate_setup(config, {})

    def test_other_roles_do_not_require_telemetry_and_active_wheels_are_accepted(self):
        left_turn = feedback(rpm=6, moving=True, torque=1)
        validate_setup(setup(DriveMode.TURN), {LEFT.address: left_turn, RIGHT.address: feedback()})
        validate_setup(setup(DriveMode.STEER), {STEERING.address: steering_feedback()})
        validate_setup(setup(assignments=(LEFT,)), {LEFT.address: feedback()})

    def test_rejects_bad_wheel_status_supply_limits_and_speed(self):
        config = setup(assignments=(LEFT,))
        for changes, reason in (
            ({"model": 888}, "ST3215"),
            ({"resolution": 2}, "Standardauflösung"),
            ({"status": 2}, "Fehler 0x02"),
            ({"temperature": 80}, "Temperaturlimit"),
            ({"voltage": 4.9}, "5,0 bis 8,4"),
            ({"mode": 0}, "Umdrehungsmodus"),
            ({"max_position": 4095}, "Winkelgrenzen"),
        ):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, reason):
                validate_setup(config, {LEFT.address: feedback(**changes)})
        with self.assertRaisesRegex(ValueError, "Keine aktuelle Rückmeldung"):
            validate_setup(config, {})
        with self.assertRaisesRegex(ValueError, "mindestens 0,732"):
            validate_setup(replace(config, rpm=0.2), {LEFT.address: feedback(phase=0)})

    def test_validates_mirrored_calibration_against_live_angle_limits(self):
        config = setup(DriveMode.STEER, (STEERING,))
        telemetry = {STEERING.address: steering_feedback(160, 230)}
        with self.assertRaisesRegex(ValueError, "außerhalb der Winkelgrenzen"):
            validate_setup(config, telemetry)
        inverted = replace(config, assignments=(replace(STEERING, reversed=True),))
        validate_setup(inverted, telemetry)
        with self.assertRaisesRegex(ValueError, "Position außerhalb"):
            validate_setup(inverted, {STEERING.address: replace(telemetry[STEERING.address], position=0)})
        with self.assertRaisesRegex(ValueError, "positive Ausschläge"):
            validate_setup(replace(inverted, steering_left=0), telemetry)
        with self.assertRaisesRegex(ValueError, "Encoderschritt"):
            validate_setup(replace(inverted, steering_left=0.01), telemetry)
