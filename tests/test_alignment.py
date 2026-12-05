import math
import unittest
from unittest.mock import patch

from alignment import MAX_SWEEP, ToolPose, axis_error, plan_nudge
from brain import Brain, MAX_NUDGES
from robot import FakeRobot
from run import command


class JawModelTests(unittest.TestCase):
    def test_only_the_left_jaw_closes_for_both_sides_and_across_angle_wrap(self):
        for heading_deg in (-170, -30, 0, 60, 170):
            heading = math.radians(heading_deg)
            for offset in (-90, -78, -13, 13, 78, 90, 167, 193):
                with self.subTest(heading=heading_deg, offset=offset):
                    pose = ToolPose(0.25 * math.cos(heading), 0.25 * math.sin(heading),
                                    heading + math.radians(offset), 0.10, 0.02)
                    for _ in range(MAX_NUDGES):
                        stroke = plan_nudge(pose, 0)
                        if stroke is None:
                            break
                        left = -math.sin(stroke.bearing), math.cos(stroke.bearing)
                        fixed_x, fixed_y = stroke.pivot
                        gaps = []
                        for sample in range(21):
                            x, y = stroke.contact(sample / 20)
                            gaps.append((x - fixed_x) * left[0] + (y - fixed_y) * left[1])
                        self.assertTrue(all(b <= a + 1e-12 for a, b in zip(gaps, gaps[1:])))
                        self.assertGreaterEqual(gaps[-1] + 1e-12, pose.width)
                        self.assertLessEqual(abs(stroke.sweep), MAX_SWEEP)
                        pose = stroke.pose_at(1)
                    self.assertAlmostEqual(axis_error(pose), 0)
                    self.assertAlmostEqual(gaps[-1], pose.width)


class AlignmentCommandTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.robot = FakeRobot(clock=lambda: self.now)
        self.messages = []
        self.robot.person_pos = [self.robot.x + 0.6, self.robot.y]
        self.brain = Brain(self.robot, say=self.messages.append)

    def tick(self):
        self.now += 0.05
        self.brain.tick(0.05)
        self.robot.step(0.05)

    def run_until(self, condition):
        for _ in range(700):
            self.tick()
            if condition():
                return
        self.fail(f"Zielzustand verfehlt: {self.brain.state}, {self.messages}")

    def test_batch_moves_only_tools_strictly_outside_tolerance_without_pickup(self):
        self.robot.rotate_tool("pliers", math.radians(12))
        self.robot.rotate_tool("wrench", math.radians(-38))
        before = self.robot.tool_poses()
        with patch.object(self.robot, "arm_nudge", wraps=self.robot.arm_nudge) as nudge:
            command(self.brain, "align-all 12")
            self.run_until(lambda: self.brain.state == "IDLE")
        self.assertEqual({call.args[0] for call in nudge.call_args_list}, {"wrench", "ratchet"})
        self.assertIsNone(self.robot.holding)
        after = self.robot.tool_poses()
        self.assertEqual(after.keys(), before.keys())
        self.assertEqual(after["pliers"], before["pliers"])
        self.assertTrue(all(abs(math.degrees(axis_error(p))) <= 12 + 1e-10 for p in after.values()))

    def test_pre_pick_remeasures_and_uses_corrected_center_across_the_sideways_position(self):
        self.robot.rotate_tool("screwdriver", math.radians(78))
        original = self.robot.tools()["screwdriver"]
        pick = self.robot.arm_pick
        observations = []

        def verify_pick(name, x, y):
            pose = self.robot.tool_poses()[name]
            self.assertAlmostEqual(axis_error(pose), 0)
            self.assertEqual((x, y), (pose.x, pose.y))
            self.assertNotEqual((x, y), original)
            observations.append(pose)
            pick(name, x, y)

        with patch.object(self.robot, "arm_pick", side_effect=verify_pick):
            command(self.brain, "bring screwdriver 0")
            self.run_until(lambda: self.robot.holding is not None)
        self.assertEqual(len(observations), 1)

    def test_unknown_pose_and_stalled_nudge_do_not_pick(self):
        with patch.object(self.robot, "tool_poses", return_value={}):
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.brain.state == "IDLE")
        self.assertIn("nicht messbar", self.messages[-1])
        with patch.object(self.robot, "arm_nudge", return_value=True) as nudge:
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.brain.state == "IDLE")
            nudge.assert_called_once()
        self.assertIn("Verbesserung", self.messages[-1])
        self.assertIsNone(self.robot.holding)

    def test_single_check_and_bring_share_the_threshold(self):
        with patch.object(self.robot, "arm_nudge", wraps=self.robot.arm_nudge) as nudge:
            command(self.brain, "check-tool ratchet 90")
            self.run_until(lambda: self.brain.state == "IDLE")
            self.assertIsNone(self.robot.holding)
            command(self.brain, "bring ratchet 90")
            self.run_until(lambda: self.robot.holding is not None)
            nudge.assert_not_called()

    def test_aligned_pick_uses_taught_grip_point_and_preserves_width_interlock(self):
        pose = ToolPose(.25, 0, 0, .10, .02, grasp_xy=(.28, .005))
        with patch.object(self.robot, "tool_poses", return_value={"ratchet": pose}), \
                patch.object(self.robot, "grasp_problem", return_value="wide", create=True) as problem, \
                patch.object(self.robot, "arm_pick", wraps=self.robot.arm_pick) as pick:
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.brain.state == "IDLE")
            pick.assert_not_called()
            problem.return_value = None
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.robot.holding is not None)
            pick.assert_called_once_with("ratchet", .28, .005)

    def test_alignment_commands_keep_an_offered_tool_in_the_hand(self):
        self.robot.arm, self.robot.holding = "handover", "pliers"
        for line in ("align-all", "check-tool ratchet", "bring ratchet"):
            self.assertIn("bereits", command(self.brain, line))
        self.assertTrue(self.brain.q.empty())
        self.assertEqual(self.robot.holding, "pliers")

    def test_batch_continues_after_an_unmeasurable_tool(self):
        self.robot.observe_table(self.robot.tools(), self.robot.tool_poses())
        observations = self.robot.tool_poses()
        del observations["wrench"]
        with patch.object(self.robot, "tool_poses", return_value=observations):
            command(self.brain, "align-all 10")
            self.run_until(lambda: self.brain.state == "IDLE")
        # Schlüssel ohne Achse und quer liegende Ratsche ohne Aktor; Zangen danach geprüft.
        self.assertIn("wrench: Lage nicht messbar", " ".join(self.messages))
        self.assertIn("pliers: liegt", " ".join(self.messages))
        self.assertTrue(self.messages[-1].endswith("2."))
        self.assertIsNone(self.robot.holding)

    def test_incomplete_strokes_have_a_retry_limit(self):
        observed = self.robot.tool_poses()

        def partial_stroke(name, nudge):
            observed[name] = nudge.pose_at(0.02)
            return True

        with patch.object(self.robot, "tool_poses", return_value=observed), \
                patch.object(self.robot, "arm_nudge", side_effect=partial_stroke) as nudge:
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.brain.state == "IDLE")
            self.assertEqual(nudge.call_count, MAX_NUDGES)
        self.assertIsNone(self.robot.holding)

    def test_queued_stop_during_measurement_prevents_grip(self):
        def observe():
            self.brain.stop()
            return {"ratchet": ToolPose(.25, 0, 0, .1, .02)}

        with patch.object(self.robot, "tool_poses", side_effect=observe):
            command(self.brain, "bring ratchet")
            self.run_until(lambda: self.brain.state == "IDLE")
        self.assertIsNone(self.robot.holding)

    def test_invalid_tolerance_leaves_robot_idle(self):
        for line in ("align-all -1", "check-tool ratchet 91", "bring ratchet nan", "align-all inf"):
            self.assertIn("0 und 90", command(self.brain, line))
        self.tick()
        self.assertEqual(self.brain.state, "IDLE")


if __name__ == "__main__":
    unittest.main()
