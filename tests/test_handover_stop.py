import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from brain import Brain
from real_robot import RealRobot


class HandoverStopTests(unittest.TestCase):
    def setUp(self):
        r = self.robot = RealRobot.__new__(RealRobot)
        r._arm_lock, r._vision_lock, r._detect_lock, r._handover_lock = (threading.Lock() for _ in range(4))
        r._handover_motion = None
        r.holding, r.arm = "pliers", "holding"
        r._follow_mode = SimpleNamespace(lock_target=False)
        r.vision_mode, r._vision_generation, r.front_view = "auto", 0, None
        r.front_active = r.table_active = r.manual_grip = False
        r.v = r.w = r._arm_jobs = r._busy_until = 0
        r.base = None
        r.calibrating = False
        r.arm_dev = Mock(loose=False)
        r.arm_dev.position.return_value = (215, 0, 100)
        r.hand_target = Mock(return_value=(310, 0, 100))
        r._arm_job = Mock()  # Auftrag wird im Test gezielt nach der Einreihung gestartet.
        self.brain = r.vision_brain = Brain(r)
        self.brain.state = "HANDOVER"

    def test_stop_revokes_waiting_job_even_after_recognition_resumes(self):
        r = self.robot
        r.arm_handover()
        pending = r._arm_job.call_args.args[0]
        self.brain.stop()
        self.brain.tick(.05)
        r.set_vision_mode("off")
        r.set_vision_mode("on")
        with patch("real_robot.threading.Thread") as follower:
            pending(r.arm_dev)
            follower.assert_not_called()
        self.assertEqual((self.brain.state, r.holding, r.arm), ("IDLE", "pliers", "holding"))
        self.assertEqual(r.arm_dev.mock_calls, [])
        # Erst eine neue, ausdrückliche Übergabe bekommt wieder eine gültige Freigabe.
        with patch("real_robot.threading.Thread") as follower:
            r.arm_handover()
            r._arm_job.call_args.args[0](r.arm_dev)
            r.arm_dev.schwenken.assert_called_once()
            follower.return_value.start.assert_called_once()

    def test_stop_while_handover_reads_position_prevents_move_or_follower(self):
        r = self.robot
        def position():
            self.brain.stop()
            return (210, 0, 100)
        r.arm_dev.position.side_effect = position
        r.arm_handover()
        with patch("real_robot.threading.Thread") as follower:
            r._arm_job.call_args.args[0](r.arm_dev)
            follower.assert_not_called()
        r.arm_dev.move.assert_not_called()
        r.arm_dev.schwenken.assert_not_called()
        r.arm_dev.handover.assert_not_called()
        self.assertEqual(r.holding, "pliers")

    def test_stop_during_follower_observation_keeps_grip_and_ends_thread(self):
        r = self.robot
        r.arm = "handover"
        reading, proceed = threading.Event(), threading.Event()
        def hand():
            reading.set()
            proceed.wait(2)
            return (340, 13, 110)
        r.hand_target = hand
        follower = threading.Thread(target=r._follow_hand, args=(None, r._begin_handover()), daemon=True)
        follower.start()
        try:
            self.assertTrue(reading.wait(1))
            self.brain.stop()
            self.brain.tick(.05)
            r.set_vision_mode("off")
            r.set_vision_mode("on")
        finally:
            proceed.set()
            follower.join(timeout=1)
        self.assertFalse(follower.is_alive())
        self.assertEqual(r.arm_dev.mock_calls, [])
        self.assertEqual((r.holding, r.arm), ("pliers", "handover"))

    def test_pick_does_not_append_direct_handover_when_stopped_after_grasp(self):
        r = self.robot
        r.arm, r.holding = "home", None
        r.greifen = SimpleNamespace(fertig=True, ziel=lambda x, y, winkel=None: (x, y, 10.0))
        r.table_dets = []
        self.assertTrue(r.arm_pick("pliers", .25, 0))
        def pick(*args, **kwargs):
            self.brain.stop()
            return True
        r.arm_dev.pick.side_effect = pick
        r._arm_job.call_args.args[0](r.arm_dev)
        r.arm_dev.move.assert_not_called()
        r.arm_dev.handover.assert_not_called()
        self.assertEqual((r.holding, r.arm), ("pliers", "holding"))

    def test_wheels_brake_before_waiting_for_an_already_started_write(self):
        r = self.robot
        motion = r._begin_handover()
        writing, finish_write, braked = threading.Event(), threading.Event(), threading.Event()
        def write(cmd):
            writing.set()
            return finish_write.wait(2)
        r.base = Mock()
        r.base.drive.side_effect = lambda v, w: braked.set() if (v, w) == (0, 0) else None
        r.v = .1
        sender = threading.Thread(target=motion.write_if_active, args=(write, {}))
        sender.start()
        self.assertTrue(writing.wait(1))
        stop = threading.Thread(target=self.brain.stop)
        stop.start()
        try:
            self.assertTrue(braked.wait(1))
        finally:
            finish_write.set()
            sender.join(timeout=2)
            stop.join(timeout=2)
        self.assertTrue(motion.stopped.is_set())
