import json
import tempfile
import threading
import time
import unittest
from contextlib import closing
from http.client import HTTPConnection
from pathlib import Path
from unittest.mock import patch

import real_robot
import roarm
from robot import FakeRobot


class PositionSerial(roarm.FakeSerial):
    def __init__(self, *args, timeout, **kwargs):
        super().__init__(*args, **kwargs)
        self.timeout = timeout
        self.write_timeout = 0.25

    @property
    def in_waiting(self):
        return len(self.buf)

    def read(self, size):
        data, self.buf = self.buf[:size], self.buf[size:]
        return data


class LiveGripperTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.arm = roarm.RoArm("memory", serial_cls=PositionSerial,
                               calibration_path=Path(directory.name) / "missing.json")

    def test_short_probe_uses_feedback_without_changing_motion_cache(self):
        original = self.arm.position()
        self.arm.s.pos = (210, -40, 60)
        self.assertEqual(self.arm.live_position(0.5, refresh=False)[1], original)
        self.assertEqual(len(self.arm.s.sent), 1)

        probe = self.arm.live_position(0, refresh=True)
        self.assertEqual(probe[1], (210, -40, 60))
        self.assertEqual(self.arm.pos, original)
        self.assertEqual(self.arm.live_position(0.5, refresh=False)[1], original)
        self.assertEqual(self.arm.s.sent, [{"T": 105}, {"T": 105}])
        self.assertEqual((self.arm.s.timeout, self.arm.s.write_timeout), (0.5, 0.25))

    def test_read_only_probe_skips_usb_when_the_motion_thread_owns_it(self):
        entered, finish = threading.Event(), threading.Event()

        def reserve_serial():
            with self.arm._io_lock:
                entered.set()
                finish.wait(2)

        motion = threading.Thread(target=reserve_serial)
        motion.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertIsNone(self.arm.live_position(0.5, refresh=True))
            self.assertEqual(self.arm.s.sent, [])
        finally:
            finish.set()
            motion.join(2)

    def test_shared_web_sample_tracks_hand_guidance_and_expires_while_busy(self):
        robot = FakeRobot()
        robot.arm_dev = self.arm
        robot._arm_lock = threading.Lock()
        self.enterContext(patch.dict(real_robot.ARMCAL, loose=True))
        server = real_robot.serve(robot, 0, host="::1")
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def get_position():
            with closing(HTTPConnection("::1", server.server_port, timeout=1)) as connection:
                connection.request("GET", "/armcal/live-position")
                with connection.getresponse() as reply:
                    self.assertEqual(reply.status, 200)
                    self.assertEqual(reply.getheader("Cache-Control"), "no-store")
                    return json.load(reply)

        def wait_for(predicate):
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                result = get_position()
                if predicate(result):
                    return result
                time.sleep(0.02)
            self.fail(f"Expected a different live-position sample, got {result!r}")

        self.assertEqual(self.arm.s.sent, [])
        first = wait_for(lambda result: result["state"] == "ok")
        self.assertEqual(first["arm"]["xyz_mm"], list(self.arm.s.pos))
        previous_count = len(self.arm.s.sent)
        for _ in range(6):
            self.assertEqual(get_position()["arm"], first["arm"])
        self.assertLess(len(self.arm.s.sent) - previous_count, 6)

        self.arm.s.pos = (220, -45, 70)
        wait_for(lambda result: result.get("arm") and result["arm"]["xyz_mm"] == list(self.arm.s.pos))
        with robot._arm_lock:
            wait_for(lambda result: result["state"] == "unavailable")
            self.assertIsNone(get_position()["arm"])
        robot.arm_dev = None
        self.assertEqual(get_position(), {"state": "disconnected", "arm": None})
        self.assertTrue(all(query == {"T": 105} for query in self.arm.s.sent))
