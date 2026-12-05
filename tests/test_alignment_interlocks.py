import unittest
from unittest.mock import patch

from brain import Brain
from robot import FakeRobot


class AlignmentInterlockTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.robot = FakeRobot(clock=lambda: self.now)
        self.robot.person_pos = [self.robot.x + .74, self.robot.y]
        self.messages = []
        self.brain = Brain(self.robot, say=self.messages.append)

    def tick(self):
        self.now += .05
        self.brain.tick(.05)
        self.robot.step(.05)

    def until(self, condition):
        for _ in range(500):
            self.tick()
            if condition():
                return
        self.fail(self.messages)

    def requests(self):
        return (lambda: self.brain.bring("ratchet"), lambda: self.brain.check_tool("ratchet"), self.brain.align_all)

    def test_reserved_gripper_denies_all_tool_commands_before_camera_lookup(self):
        for blocked in (False, True):
            self.robot.arm = "blocked" if blocked else "home"
            self.robot.manual_grip = not blocked
            with patch.object(self.robot, "tools", side_effect=AssertionError("Kamera angefordert")):
                for request in self.requests():
                    self.assertIn("Loslassen", request())
            self.assertTrue(self.brain.q.empty())

    def test_manual_grip_winning_queue_race_blocks_all_alignment_dispatch(self):
        self.brain.grip()
        for request in self.requests():
            request()
        self.tick()
        self.assertTrue(self.robot.manual_grip)
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(sum("Manueller Griff" in msg for msg in self.messages), 3)

    def test_block_during_nudge_keeps_tool_in_place_and_open_unlocks_next_check(self):
        self.brain.check_tool("ratchet", 0)
        self.until(lambda: self.robot.active_nudge is not None)
        self.tick()
        pose = self.robot.tool_poses()["ratchet"]
        self.assertIn("laufenden Auftrag", self.brain.grip())
        self.robot.arm = "blocked"
        self.tick()
        self.assertIsNone(self.robot.active_nudge)
        self.assertEqual(self.robot.arm, "blocked")
        self.assertEqual(self.robot.tool_poses()["ratchet"], pose)
        self.brain.release()
        self.tick()
        self.assertEqual(self.robot.arm, "home")
        self.brain.check_tool("ratchet", 0)
        self.until(lambda: self.brain.state == "IDLE")
        self.assertIn("innerhalb der Toleranz", self.messages[-1])

    def test_hand_offer_reserves_gripper_through_timeout_until_explicit_open(self):
        self.brain.fistbump()
        self.until(lambda: self.brain.state == "FISTBUMP")
        self.assertIn("Loslassen", self.brain.align_all())
        self.until(lambda: self.brain.state == "IDLE")
        self.assertIn("Loslassen", self.brain.check_tool("pliers"))
        self.brain.release()
        self.tick()
        self.brain.check_tool("pliers")
        self.until(lambda: self.brain.state == "IDLE")
        self.assertIn("innerhalb der Toleranz", self.messages[-1])

    def test_refused_pick_after_measurement_stops_without_handover_or_retry(self):
        with patch.object(self.robot, "arm_pick", return_value=False) as pick:
            self.brain.bring("pliers")
            self.until(lambda: self.brain.state == "IDLE")
            self.tick()
            pick.assert_called_once()
        self.assertIsNone(self.robot.holding)
        self.assertEqual(self.brain.tries, 0)
        self.assertIn("Greiffreigabe veraltet", self.messages[-1])

    def test_state_change_while_camera_runs_prevents_aligned_pick(self):
        observe = self.robot.tool_poses
        def reserve():
            self.robot.manual_grip = True
            return observe()
        with patch.object(self.robot, "tool_poses", side_effect=reserve), patch.object(self.robot, "arm_pick") as pick:
            self.brain.bring("pliers")
            self.until(lambda: self.brain.state == "IDLE")
            pick.assert_not_called()
        self.assertIn("Manueller Griff", self.messages[-1])

    def test_reserved_gripper_while_driving_ends_delivery_before_pickup(self):
        self.robot.person_pos = [2.4, 1]
        self.brain.bring("pliers")
        self.until(lambda: self.brain.state == "DRIVE" and self.robot.v > 0)
        self.robot.manual_grip = True
        self.tick()
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))
        self.assertIsNone(self.robot.holding)


if __name__ == "__main__":
    unittest.main()
