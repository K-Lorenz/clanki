import math
import unittest

from brain import Brain
from robot import FakeRobot


MODES = ("white_cap", "person", "red_hair")
DEFAULTS = {"speed": 0.15, "detection_fps": 3, "search_angle": 180, "stop_distance": 1.5,
            "distance_tolerance": .20, "center_tolerance": 20, "target": "white_cap", "drive_while_gripping": False}


class FollowSettingsTest(unittest.TestCase):
    def start_follow(self, mode, **settings):
        robot = FakeRobot()
        robot.x = robot.y = 3.0
        robot.obstacles = []
        robot.person_appearance = mode
        robot.person_pos = [7, 3]
        brain = Brain(robot, say=lambda text: None)
        if settings:
            brain.set_follow_settings(**settings)
        brain.follow(mode)
        brain.tick(0)
        return brain, robot

    def test_defaults_updates_and_independent_snapshots(self):
        brain = Brain(FakeRobot())
        self.assertEqual(brain.follow_settings, DEFAULTS)
        snapshot = brain.follow_settings
        snapshot["speed"] = 99
        self.assertEqual(brain.follow_settings, DEFAULTS)
        for values in ({"speed": .05, "detection_fps": 2, "search_angle": 0, "stop_distance": .6,
                        "distance_tolerance": .05, "center_tolerance": 5, "target": "person", "drive_while_gripping": True},
                       {"speed": .30, "detection_fps": 8, "search_angle": 180, "stop_distance": 3.0,
                        "distance_tolerance": .50, "center_tolerance": 60, "target": "red_hair", "drive_while_gripping": False}):
            saved = brain.set_follow_settings(**values)
            self.assertEqual(saved, values)
            saved["stop_distance"] = -1
            self.assertEqual(brain.follow_settings, values)
        self.assertEqual(Brain(FakeRobot()).follow_settings, DEFAULTS)

    def test_invalid_update_rejects_all_fields(self):
        brain = Brain(FakeRobot())
        for field, invalid_values in (("speed", (.049, .301, math.nan, "schnell")),
                                      ("detection_fps", (1, 9, 3.5, True, None, "4", math.inf, math.nan)),
                                      ("search_angle", (-1, 181, math.inf, False)),
                                      ("stop_distance", (.59, 3.01, None)),
                                      ("distance_tolerance", (.049, .501, False, None, "0.2", math.nan)),
                                      ("center_tolerance", (0, 65, 20.5, True, None, "20", math.nan)),
                                      ("drive_while_gripping", (0, 1, None, "true")),
                                      ("target", ("green_cap", None, True)),
                                      ("unknown", (1,))):
            for value in invalid_values:
                with self.subTest(field=field, value=value):
                    updates = dict(detection_fps=7, speed=.25, stop_distance=2)
                    updates[field] = value
                    with self.assertRaises(ValueError):
                        brain.set_follow_settings(**updates)
                    self.assertEqual(brain.follow_settings, DEFAULTS)
                    self.assertEqual(brain.robot.detection_fps, 3)

    def test_detection_rate_updates_idle_and_running_orders(self):
        for order in ("come", "follow", "bring"):
            with self.subTest(order=order):
                robot = FakeRobot()
                brain = Brain(robot)
                self.assertEqual(robot.detection_fps, 3)
                brain.set_follow_settings(detection_fps=8)
                self.assertEqual(robot.detection_fps, 8)
                if order == "bring":
                    brain.bring("pliers")
                else:
                    getattr(brain, order)()
                brain.tick(.05)
                brain.set_follow_settings(detection_fps=2.0)
                self.assertEqual(brain.goal, order)
                self.assertEqual(robot.detection_fps, 2)
                self.assertIsInstance(robot.detection_fps, int)
                brain.stop()
                brain.tick(.05)
                self.assertEqual(robot.detection_fps, 2)

    def test_live_speed_applies_to_forward_tracking_and_search(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                brain, robot = self.start_follow(mode)
                self.assertAlmostEqual(robot.v, .15)
                for speed in (.05, .30):
                    brain.set_follow_settings(speed=speed)
                    brain.tick(.05)
                    self.assertAlmostEqual(robot.v, speed)
                # Dieselbe Sichtung am Bildrand nachführen; hohe Einstellung dreht schneller.
                robot.person_pos = [5.0, 4.0]
                turns = []
                for speed in (.05, .30):
                    brain.set_follow_settings(speed=speed)
                    brain.tick(.05)
                    self.assertEqual(robot.v, 0)
                    turns.append(robot.w)
                self.assertGreater(turns[0], 0)
                self.assertGreater(turns[1], turns[0])

                robot.person_pos = [20, 20]
                brain.tick(2.99)
                self.assertEqual(brain.cmd, (0, 0))
                brain.tick(.02)
                fast = robot.w
                self.assertGreater(fast, 0)
                brain.set_follow_settings(speed=.05)
                brain.tick(.05)
                self.assertEqual(robot.v, 0)
                self.assertGreater(robot.w, 0)
                self.assertLess(robot.w, fast)
                brain.stop()
                self.assertEqual(brain.cmd, (0, 0))
                brain.tick(30)
                self.assertEqual(brain.cmd, (0, 0))

    def test_stop_distance_brakes_early_and_applies_to_running_follow(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                brain, robot = self.start_follow(mode, speed=.30)
                # Freier LiDAR-Korridor: hier bremst allein der gewünschte Personenabstand.
                robot.scan = lambda: [(math.radians(a), 5.0) for a in range(-180, 180, 5)]
                robot.follow_image_offset = lambda: 0.0
                for stop in (.6, 1.5, 3.0):
                    brain.set_follow_settings(stop_distance=stop)
                    speeds = []
                    for gap in (1.0, .45, .25, .20, 0, -.20, -.25, -.45):
                        robot.follow_person = lambda distance=stop + gap: (0, distance)
                        brain.tick(.05)
                        speeds.append(robot.v)
                    self.assertAlmostEqual(speeds[0], .30)
                    self.assertEqual(speeds, sorted(speeds, reverse=True))
                    self.assertTrue(0 < speeds[2] <= speeds[1] < .30, speeds)
                    self.assertEqual(speeds[3:6], [0, 0, 0])
                    self.assertLess(speeds[-2], 0)

    def test_explicit_target_change_rebinds_continuous_follow(self):
        brain, robot = self.start_follow("white_cap")
        self.assertGreater(robot.v, 0)
        brain.set_follow_settings(target="red_hair")
        brain.tick(.05)
        self.assertEqual(brain.state, "FOLLOW")
        self.assertEqual(brain.cmd, (0, 0))
        robot.person_appearance = "red_hair"
        brain.tick(.05)
        self.assertGreater(robot.v, 0)

    def test_search_delay_side_and_angle_limit(self):
        for mode in MODES:
            for angle, side in ((0, 1), (23, -1), (180, 1)):
                with self.subTest(mode=mode, angle=angle):
                    brain, robot = self.start_follow(mode, search_angle=angle)
                    if side < 0:
                        robot.person_pos = [5.0, 2.0]
                        brain.tick(.05)
                    else:
                        # Neuer Auftrag ohne erste Sichtung beginnt mit der Linkssuche.
                        robot.person_pos = [20, 20]
                        brain.follow(mode)
                        brain.tick(0)
                    robot.person_pos = [20, 20]
                    brain.tick(2.99)
                    self.assertEqual(brain.cmd, (0, 0))
                    brain.tick(.02)
                    swept = 0.0
                    dt = .1
                    for _ in range(500):
                        self.assertEqual(robot.v, 0)
                        self.assertGreaterEqual(side * robot.w, 0)
                        swept += abs(robot.w) * dt
                        robot.step(dt)
                        brain.tick(dt)
                    self.assertAlmostEqual(math.degrees(swept), angle, delta=.3)
                    self.assertEqual(brain.cmd, (0, 0))
                    self.assertEqual((robot.x, robot.y), (3.0, 3.0))

    def test_stopped_search_consumes_no_angle_and_live_reduction_limits_the_rest(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                brain, robot = self.start_follow(mode, search_angle=40)
                robot.person_pos = [20, 20]
                robot.follow_search_ready = lambda: False
                brain.tick(8)
                self.assertEqual(brain.cmd, (0, 0))
                del robot.follow_search_ready
                robot.scan = lambda: [(-math.pi, .25), (0, 4)]
                brain.tick(8)
                self.assertEqual(brain.cmd, (0, 0))
                del robot.scan
                brain.tick(.05)
                self.assertGreater(robot.w, 0)
                for _ in range(4):
                    robot.step(.05)
                    brain.tick(.05)
                brain.set_follow_settings(search_angle=15)
                for _ in range(150):
                    robot.step(.05)
                    brain.tick(.05)
                self.assertAlmostEqual(math.degrees(robot.th), 15, delta=.3)
                self.assertEqual(brain.cmd, (0, 0))
