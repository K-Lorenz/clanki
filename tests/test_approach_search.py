import math
import unittest
from unittest.mock import Mock, patch

from brain import Brain, LINES
from robot import FakeRobot


class ApproachSearchTest(unittest.TestCase):
    def setUp(self):
        self.time = 0.0
        self.robot = FakeRobot(clock=lambda: self.time)
        self.robot.x = self.robot.y = 3.0
        self.robot.obstacles = []
        self.brain = Brain(self.robot, say=lambda text: None)
        self.brain.set_follow_settings(target="person", search_angle=20)

    def tick(self, dt=.05):
        self.robot.step(dt)
        self.time += dt
        self.brain.tick(dt)

    def person_at(self, side, distance=2.0):
        angle = self.robot.th + math.radians(side)
        self.robot.person_pos = [self.robot.x + distance * math.cos(angle),
                                 self.robot.y + distance * math.sin(angle)]

    def start(self, action):
        if action == "bring":
            self.brain.bring("pliers")
        else:
            getattr(self.brain, action)()
        self.brain.tick(0)

    def check_exit(self, action, side):
        self.person_at(side)
        self.start(action)
        for _ in range(120):
            self.tick()
            if self.robot.v > 0:
                break
        self.assertGreater(self.robot.v, 0)
        self.robot.person_pos = [20, 20]
        self.tick()
        self.assertEqual(self.brain.cmd, (0, 0))
        stop_position = (self.robot.x, self.robot.y)
        self.tick(2.90)
        self.assertEqual(self.brain.cmd, (0, 0))
        self.tick(.11)
        self.assertEqual(self.robot.v, 0)
        self.assertGreater(self.robot.w * side, 0)
        self.assertEqual((self.robot.x, self.robot.y), stop_position)

    def test_come_exit_left_then_find_same_person(self):
        self.check_exit("come", 12)
        self.person_at(7)
        self.tick()
        self.tick()
        self.assertGreater(self.robot.v, 0)
        self.assertNotEqual(self.brain.state, "IDLE")
        self.brain.stop()
        self.assertEqual(self.brain.cmd, (0, 0))
        self.tick()
        self.assertEqual(self.brain.state, "IDLE")

    def test_bring_exit_right_then_abort_at_angle_limit(self):
        self.check_exit("bring", -12)
        for _ in range(260):
            self.assertEqual(self.robot.v, 0)
            self.assertLessEqual(self.robot.w, 0)
            self.tick()
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertIn("pliers", self.robot.on_table)
        self.assertEqual(self.robot.arm, "home")

    def test_empty_start_waits_and_searches_without_forward_motion(self):
        self.robot.person_pos = [20, 20]
        self.start("come")
        self.tick(2.99)
        self.assertEqual(self.brain.cmd, (0, 0))
        self.robot.scan = lambda: [(-math.pi, .2), (0, 4)]
        self.tick(.02)
        self.assertEqual(self.brain.cmd, (0, 0))
        del self.robot.scan
        self.tick()
        self.assertEqual(self.robot.v, 0)
        self.assertGreater(self.robot.w, 0)
        self.brain.stop()
        self.assertEqual(self.brain.cmd, (0, 0))
        self.tick(8)
        self.assertEqual(self.brain.state, "IDLE")

    def test_slow_come_reaches_a_narrow_stop_zone(self):
        self.brain.set_follow_settings(speed=.05, stop_distance=1.5, distance_tolerance=.05)
        self.person_at(0, 2.7)
        said = []
        self.brain.say = said.append
        self.start("come")
        for _ in range(1200):
            self.tick()
            if self.brain.state == "IDLE":
                break
        self.assertEqual(self.brain.state, "IDLE")
        self.assertTrue(any(line in LINES["here"] for line in said))
        self.assertTrue(1.45 <= self.robot.person()[1] <= 1.55)

    def test_initial_come_waits_after_one_sweep_and_can_acquire_much_later(self):
        self.robot.person_pos = [20, 20]
        self.start("come")
        for _ in range(400):
            self.tick(.1)
            self.assertEqual(self.robot.v, 0)
        self.assertEqual(self.brain.state, "FIND_PERSON")
        self.assertEqual(self.brain.cmd, (0, 0))
        x, y, yaw = self.robot.pose()
        self.assertEqual((x, y), (3.0, 3.0))
        self.assertAlmostEqual(math.degrees(yaw), 20.0, delta=.25)
        self.tick(10)
        self.assertEqual(self.robot.pose(), (x, y, yaw))
        self.person_at(0, 2.8)
        self.tick()
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertGreater(self.robot.v, 0)
        self.assertAlmostEqual(math.dist(self.brain.come_point, self.robot.person_pos), 0)

    def test_initial_come_waits_for_a_fresh_unambiguous_camera_frame(self):
        self.robot.person_pos = [20, 20]
        self.start("come")
        with patch.object(self.robot, "follow_search_ready", return_value=False):
            self.tick(20)  # Kamera veraltet oder nicht verfügbar: kein Suchlauf
            self.assertEqual(self.brain.cmd, (0, 0))
            self.assertEqual(self.brain.state, "FIND_PERSON")
        with patch.object(self.robot, "follow_ambiguous", return_value=True), \
                patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as selector:
            self.tick()
            self.assertEqual(self.brain.cmd, (0, 0))
            self.assertEqual(self.brain.state, "FIND_PERSON")
            selector.assert_called_once_with("person", lock_target=True)
        self.tick()
        self.assertEqual(self.robot.v, 0)
        self.assertGreater(self.robot.w, 0)  # erste bestätigte Leersichtung erst nach 20 s
        self.person_at(0, 2.6)
        self.tick()
        self.assertGreater(self.robot.v, 0)
        # Ab Zielbindung wird derselbe mehrdeutige Befund zum Abbruch.
        self.robot.person_pos = [20, 20]
        with patch.object(self.robot, "follow_ambiguous", return_value=True):
            self.tick()
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))

    def test_come_after_first_lock_aborts_when_the_search_expires(self):
        said = []
        self.brain.say = said.append
        self.check_exit("come", -12)
        for _ in range(160):
            self.tick(.1)
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertTrue(any(line in LINES["lost"] for line in said))
        self.assertFalse(any(line in LINES["here"] for line in said))

    def test_initial_bring_can_acquire_after_an_empty_sweep_and_ambiguity(self):
        self.robot.person_pos = [20, 20]
        self.start("bring")
        for _ in range(250):
            self.tick(.1)
        self.assertEqual(self.brain.state, "FIND_PERSON")
        self.assertAlmostEqual(math.degrees(self.robot.th), 20.0, delta=.25)
        self.assertEqual(self.brain.cmd, (0, 0))
        with patch.object(self.robot, "follow_ambiguous", return_value=True), \
                patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as selector:
            self.tick()
            self.assertEqual(self.brain.cmd, (0, 0))
            selector.assert_called_once_with("person", lock_target=True)
        self.person_at(0, 2.0)
        self.tick()
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertGreater(self.robot.v, 0)
        self.assertIn("pliers", self.robot.on_table)

    def test_bring_turns_towards_the_live_head_then_picks_at_reach(self):
        self.brain.set_follow_settings(stop_distance=2.8, center_tolerance=10, speed=.05)
        self.person_at(20, 1.7)
        self.start("bring")
        self.assertEqual(self.robot.v, 0)
        slow_turn = self.robot.w
        self.assertGreater(slow_turn, 0)
        self.brain.set_follow_settings(speed=.30)
        self.person_at(-20, 1.7)  # dieselbe Person geht seitlich weiter
        self.brain.tick(.05)
        self.assertEqual(self.robot.v, 0)
        self.assertLess(self.robot.w, -slow_turn)
        self.person_at(0, 1.5)  # schon im üblichen Folgeabstand, für eine Übergabe noch zu weit
        self.brain.tick(.05)
        self.assertGreater(self.robot.v, 0)
        self.assertEqual(self.brain.state, "DRIVE")
        self.person_at(20, .70)  # der nahe Körper im LiDAR blockiert die Drehung
        self.brain.tick(.05)
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(self.brain.state, "DRIVE")
        self.person_at(0, .751)
        self.brain.tick(.05)
        self.assertEqual(self.brain.state, "DRIVE")
        self.person_at(0, .75)
        self.brain.tick(.05)
        self.assertEqual(self.brain.state, "PICK")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertIn("pliers", self.robot.on_table)

    def test_slow_bring_reaches_handover_range_with_the_normal_standoff_set_to_three_meters(self):
        self.brain.set_follow_settings(speed=.05, stop_distance=3, distance_tolerance=.05)
        self.person_at(0, 1.45)
        self.start("bring")
        self.assertGreater(self.robot.v, 0)
        for _ in range(1200):
            self.tick(.05)
            if self.brain.state == "PICK":
                break
        self.assertEqual(self.brain.state, "PICK")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertLessEqual(self.robot.follow_person()[1], .75)
        self.assertEqual(getattr(self.robot, "collisions", 0), 0)

    def test_delivery_avoids_the_table_while_the_person_is_near_the_image_edge(self):
        self.robot.x = self.robot.y = 1.0
        self.robot.obstacles = [(4.0, 2.5, .4)]
        self.robot.person_pos = [6.0, 4.0]
        self.start("bring")
        passed_with_target_at_edge = False
        for _ in range(1600):
            self.tick()
            if self.brain.state == "PICK":
                break
            self.assertEqual(self.brain.state, "DRIVE")
            self.assertLessEqual(abs(self.robot.w), 1.0)
            self.assertTrue(0 <= self.robot.v <= .15)
            if self.robot.v == 0 and self.robot.w:
                self.assertGreater(min(d for _, d in self.robot.scan()), .60)
            if self.robot.v > 0 and abs(self.robot.follow_image_offset()) > .65:
                passed_with_target_at_edge = True
        self.assertTrue(passed_with_target_at_edge)
        self.assertEqual(self.brain.state, "PICK")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(getattr(self.robot, "collisions", 0), 0)

    def test_sideways_only_corridor_does_not_bypass_the_turn_guard(self):
        self.person_at(0, 2.0)
        for scan in ([(0, .50), (math.pi / 2, 4.0)], [(a, .50) for a, _ in self.robot.scan()]):
            with self.subTest(scan=scan), patch.object(self.robot, "scan", return_value=scan):
                self.start("bring")
                self.assertEqual(self.brain.cmd, (0, 0))
                self.assertEqual(self.brain.state, "DRIVE")

    def test_unloaded_home_arm_reapproaches_same_recipient_without_rebinding(self):
        self.person_at(0, .65)
        self.start("bring")
        self.assertEqual(self.brain.state, "PICK")
        self.person_at(0, 1.25)
        with patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as selector:
            self.brain.tick(.05)
            self.brain.tick(.05)
            self.assertEqual(self.brain.state, "DRIVE")
            self.assertGreater(self.robot.v, 0)
            self.assertIsNone(self.robot.holding)
            self.person_at(0, .65)
            self.brain.tick(.05)
            self.assertEqual(self.brain.state, "PICK")
            self.assertEqual(self.brain.cmd, (0, 0))
            selector.assert_not_called()

    def test_intermediate_stops_and_reaching_the_waypoint_do_not_announce_arrival(self):
        said = []
        self.brain.say = said.append
        self.person_at(0, 2.8)
        destination = tuple(self.robot.person_pos)
        self.start("come")
        self.assertGreater(self.robot.v, 0)
        # Die Person ist noch weit weg, der Weg aber bereits versperrt.
        self.person_at(0, 2.4)
        normal_scan = self.robot.scan()
        with patch.object(self.robot, "scan", return_value=[(a, .30) for a, _ in normal_scan]):
            self.tick()
            self.assertEqual(self.brain.cmd, (0, 0))
            self.assertEqual(self.brain.state, "DRIVE")
        self.robot.person_pos = [20, 20]
        self.tick()
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertEqual(self.brain.come_point, destination)
        self.assertFalse(any(line in LINES["here"] for line in said))
        # Am gespeicherten Punkt steht die Zielperson inzwischen weiter weg.
        self.robot.x, self.robot.y = destination
        self.person_at(0, 2.4)
        self.tick()
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertFalse(any(line in LINES["here"] for line in said))
        # Erst den Kopf zentrieren, wenn die Person seitlich ins Abstandsband tritt.
        self.person_at(25, 1.5)
        self.tick()
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertEqual(self.robot.v, 0)
        self.assertGreater(self.robot.w, 0)
        self.person_at(0, 1.5)
        self.brain.tick(.05)
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.person_at(0, 3.0)
        self.tick(1)
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(sum(line in LINES["here"] for line in said), 1)
        self.start("come")
        self.assertGreater(self.robot.v, 0)  # neuer Auftrag erfasst einen neuen Punkt

    def test_come_finishes_early_when_the_person_steps_into_the_centered_band(self):
        said = []
        self.brain.say = said.append
        self.person_at(0, 3.0)
        self.start("come")
        self.assertGreater(self.robot.v, 0)
        self.assertAlmostEqual(math.dist(self.brain.come_point, self.robot.pose()[:2]), 3)
        self.person_at(0, 1.5)
        self.brain.tick(.05)  # die Basis selbst ist noch nicht gefahren
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(sum(line in LINES["here"] for line in said), 1)

    def test_substitute_near_gripper_cannot_take_tool(self):
        self.check_exit("bring", 12)
        self.person_at(0, .65)  # eine andere Person steht in Übergabereichweite
        self.robot.follow_person = lambda: None
        self.robot.follow_ambiguous = lambda: True
        self.robot.arm_pick = Mock()
        self.robot.arm_handover = Mock()
        self.tick()
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        for _ in range(80):
            self.tick()
        self.robot.arm_pick.assert_not_called()
        self.robot.arm_handover.assert_not_called()

    def test_bring_rechecks_recipient_before_offering_tool(self):
        self.person_at(0, .65)
        self.start("bring")
        for _ in range(200):
            self.tick()
            if self.robot.holding:
                break
        self.assertEqual(self.robot.holding, "pliers")
        self.robot.follow_person = lambda: None
        self.robot.follow_ambiguous = lambda: True
        self.robot.arm_handover = Mock()
        for _ in range(100):
            self.tick()
        self.assertEqual(self.brain.state, "IDLE")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.robot.arm_handover.assert_not_called()

    def test_come_keeps_world_destination_while_follow_updates(self):
        self.robot.scan = lambda: [(math.radians(a), 5.0) for a in range(-180, 180, 5)]
        for action in ("come", "follow"):
            with self.subTest(action=action):
                self.person_at(15, 3.0)
                self.start(action)
                self.brain.tick(.05)
                for angle in range(15, -16, -1):
                    self.person_at(angle, 3.0)
                    self.brain.tick(.05)
                if action == "come":
                    self.assertGreater(self.robot.w, 0)  # erster Zielpunkt liegt weiter links
                    self.robot.th += math.radians(18)  # Person bleibt am rechten Rand im Sichtfeld
                    self.brain.tick(.05)
                    self.assertLess(self.robot.w, 0)  # nach eigener Linksdrehung liegt er rechts
                else:
                    self.assertLess(self.robot.w, 0)  # dieselbe Person steht inzwischen rechts
                self.brain.stop()
                self.brain.tick(.05)

    def test_changing_recipient_cancels_come_and_bring(self):
        for action in ("come", "bring"):
            with self.subTest(action=action):
                self.brain.set_follow_settings(target="person")
                self.person_at(0)
                self.start(action)
                self.brain.tick(.05)
                self.brain.set_follow_settings(target="red_hair")
                self.brain.tick(.05)
                self.assertEqual(self.brain.state, "IDLE")
                self.assertEqual(self.brain.cmd, (0, 0))
                self.assertIn("pliers", self.robot.on_table)
