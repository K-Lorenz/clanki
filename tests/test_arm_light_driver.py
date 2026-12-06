import threading
import unittest
from unittest.mock import patch

from roarm import FakeSerial, MotionDenied, RoArm


class ArmLightDriverTests(unittest.TestCase):
    def setUp(self):
        self.arm = RoArm("memory", serial_cls=FakeSerial)

    def test_on_and_off_preserve_feedback_while_joints_are_loose(self):
        arm = self.arm
        self.assertIsNone(arm.arm_light_enabled)
        arm.torque(False)
        pose = arm.position()
        self.assertIsNotNone(pose)
        stamp = arm._feedback_stamp
        arm.s.sent.clear()

        # Auch eine zweite serielle Anfrage darf diese Übertragung nicht unterbrechen.
        arm._io_lock = threading.Lock()
        write = arm.s.write

        def checked_write(data):
            self.assertTrue(arm._io_lock.locked())
            return write(data)

        with patch.object(arm.s, "write", side_effect=checked_write):
            arm.set_arm_light(True)
            self.assertIs(arm.arm_light_enabled, True)
            arm.set_arm_light(False)
            self.assertIs(arm.arm_light_enabled, False)
        with self.assertRaises(MotionDenied):
            arm.home()
        self.assertEqual(arm.s.sent, [{"T": 114, "led": 255}, {"T": 114, "led": 0}])
        self.assertEqual((arm.pos, arm._feedback_stamp), (pose, stamp))

    def test_invalid_values_do_not_change_last_command_or_write_anything(self):
        arm = self.arm
        arm.send(T=114, led=0)
        for value in (0, 1, None, "off"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                arm.set_arm_light(value)
        for command in ({"T": 114}, {"T": 114, "led": False}, {"T": 114, "led": 1},
                        {"T": 114.0, "led": 255}, {"T": 114, "led": 0, "x": 100}):
            with self.subTest(command=command), self.assertRaises(ValueError):
                arm.send(**command)
        self.assertIs(arm.arm_light_enabled, False)
        self.assertEqual(arm.s.sent, [{"T": 114, "led": 0}])

    def test_short_write_and_port_error_mark_last_command_unknown(self):
        for result in (0, 3, None, OSError("Port getrennt")):
            with self.subTest(result=result):
                self.arm.set_arm_light(True)
                kwargs = {"side_effect": result} if isinstance(result, OSError) else {"return_value": result}
                with patch.object(self.arm.s, "write", **kwargs), self.assertRaises(OSError):
                    self.arm.set_arm_light(False)
                self.assertIsNone(self.arm.arm_light_enabled)


if __name__ == "__main__":
    unittest.main()
