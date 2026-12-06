import json
import unittest
from hashlib import sha256
from pathlib import Path
from unittest.mock import Mock, patch

import pygame

from brain import Brain, FACE_SLEEP_AFTER
from face_display import FacePlayer, face_window_needs_redraw, hide_face_cursor, open_face_screen
from robot import FakeRobot


ASSETS = Path(__file__).resolve().parents[1] / "faces"
MOVEMENTS = {
    "searching", "forward", "reverse", "turn_left", "turn_right", "stopped",
    "picking", "offering", "releasing", "light_on", "fistbump",
}
EMOTIONS = {
    "idle", "listening", "speaking", "holding", "happy", "curious", "excited",
    "surprised", "confused", "worried", "disappointed", "sleepy",
}


class BrainFaceTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.robot = FakeRobot(clock=lambda: self.now)
        self.brain = Brain(self.robot, say=lambda _: None, clock=lambda: self.now)

    def advance(self, seconds, until=None):
        faces = set()
        for _ in range(round(seconds / 0.05)):
            self.now += 0.05
            self.brain.tick(0.05)
            self.robot.step(0.05)
            face = self.brain.face
            self.assertIn(face, MOVEMENTS | EMOTIONS)
            faces.add(face)
            if face == until:
                break
        return faces

    def test_delivery_distinguishes_each_actuator_phase(self):
        self.assertEqual(self.brain.face, "idle")
        self.brain.bring("pliers")
        driving = self.advance(0.5)
        self.assertTrue(driving & {"forward", "turn_left", "turn_right"}, driving)
        self.assertEqual(self.robot.arm, "home", "Clanki drives to the person before picking")
        delivery = self.advance(90, until="holding")

        self.assertTrue(
            {"picking", "offering", "holding"}.issubset(delivery),
            delivery,
        )
        self.assertEqual(self.robot.holding, "pliers")
        recipient = self.robot.person_pos.copy()
        self.robot.person_pos = [30.0, 30.0]
        self.advance(.2)
        self.assertEqual(self.brain.state, "WAIT_RECIPIENT")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.assertEqual(self.robot.holding, "pliers")
        self.robot.person_pos = recipient
        self.advance(2)
        self.assertEqual(self.brain.state, "HANDOVER")
        self.assertIsNotNone(self.brain.offered)
        self.brain.release()
        self.advance(0.25)
        self.assertEqual(self.brain.face, "holding")
        self.assertEqual(self.robot.holding, "pliers")
        release = self.advance(8, until="reverse")
        self.assertTrue({"releasing", "happy", "reverse"}.issubset(release), release)
        self.assertEqual(self.brain.state, "FOLLOW")
        self.assertTrue(self.robot.handover_opened() and self.robot.has_locked_recipient())
        self.assertIsNone(self.robot.holding)

    def test_following_shows_reverse_only_with_measured_clearance(self):
        self.robot.person_pos = [1.65, 1.0]
        self.brain.follow()
        self.advance(0.05)
        self.assertEqual(self.brain.face, "reverse")

        self.robot.measured_scan = lambda: []
        self.advance(0.05)
        self.assertEqual(self.brain.face, "idle")
        self.assertEqual(self.brain.cmd, (0, 0))

    def test_steering_faces_follow_the_direction_of_the_robot(self):
        for y, face in ((3.0, "forward"), (4.0, "turn_left"), (2.0, "turn_right")):
            with self.subTest(face=face):
                self.robot.x, self.robot.y, self.robot.th = 4.0, 3.0, 0.0
                self.robot.person_pos = [6.0, y]
                self.robot.obstacles = []
                self.brain.come()
                self.advance(0.1)
                self.assertEqual(self.brain.face, face)

    def test_faces_follow_manual_drive_commands(self):
        for speeds, face in (((0.2, 0), "forward"), ((-0.2, 0), "reverse"),
                             ((0, 0.6), "turn_left"), ((0, -0.6), "turn_right"),
                             ((0, 0), "idle")):
            with self.subTest(face=face):
                # The browser steering panel calls Robot.drive directly.
                self.robot.drive(*speeds)
                self.advance(0.05)
                self.assertEqual(self.brain.face, face)

    def test_pad_wakes_on_motion_and_shows_stop_once_on_release(self):
        self.now += FACE_SLEEP_AFTER + 1
        self.brain.drive_manually(0, 0)
        self.advance(0.05)
        self.assertEqual(self.brain.face, "sleepy")

        for speeds, face in (((0.2, 0), "forward"), ((0, 0.6), "turn_left"),
                             ((-0.2, 0), "reverse"), ((0, -0.6), "turn_right")):
            self.brain.drive_manually(*speeds)
            self.advance(0.05)
            self.assertEqual(self.brain.face, face)
        self.brain.drive_manually(0, 0)
        self.advance(0.05)
        self.assertEqual(self.brain.face, "stopped")
        for _ in range(8):
            self.brain.drive_manually(0, 0)
            self.advance(0.2)
        self.assertEqual(self.brain.face, "idle")

    def test_gripper_face_follows_confirmed_action(self):
        self.now += FACE_SLEEP_AFTER + 1
        self.brain.grip()
        self.advance(0.05)
        self.assertEqual(self.brain.face, "picking")
        self.brain.open_grip()
        self.advance(0.05)
        self.assertEqual(self.brain.face, "releasing")
        self.advance(1.5)
        self.robot.holding = "pliers"
        self.brain.grip()
        self.advance(0.05)
        self.assertEqual(self.brain.face, "idle")

    def test_stop_overrides_motion_immediately_and_expires(self):
        self.robot.person_pos = [1.0, 5.0]
        self.brain.come()
        self.advance(0.05)
        self.assertEqual(self.brain.face, "searching")
        self.brain.stop()
        self.assertEqual(self.brain.face, "stopped")
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))
        self.advance(2)
        self.assertEqual(self.brain.face, "idle")

    def test_lost_person_worry_is_followed_by_searching_again(self):
        self.robot.person_pos = [3.0, 1.0]
        self.brain.come()
        self.advance(0.1)
        self.assertEqual(self.brain.face, "forward")

        self.robot.person_pos = [30.0, 30.0]
        self.advance(0.5)
        self.assertEqual(self.brain.face, "worried")
        self.assertIn("searching", self.advance(4.5, until="searching"))

    def test_stalled_delivery_shows_worry_until_person_approaches(self):
        self.robot.drive = lambda _v, _w: None
        self.robot.person_pos = [4.0, 1.0]
        self.brain.bring("pliers")
        self.assertIn("worried", self.advance(8, until="worried"))
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertIsNone(self.robot.holding)

        self.robot.person_pos = [1.65, 1.0]
        self.assertIn("picking", self.advance(1, until="picking"))

    def test_dropped_tool_triggers_surprise_and_regrip(self):
        self.robot.person_pos = [1.65, 1.0]
        self.brain.bring("pliers")
        self.assertIn("picking", self.advance(8, until="picking"))
        self.robot.on_table["pliers"] = (0.2, 0.0)
        self.robot.dropped = True

        self.assertIn("surprised", self.advance(0.5))
        self.assertIn("picking", self.advance(8, until="picking"))
        self.assertEqual(self.robot.holding, "pliers")

    def test_outcome_reactions_return_to_idle(self):
        self.brain.bring("hammer")
        self.assertEqual(self.brain.face, "confused")
        self.advance(5)
        self.assertEqual(self.brain.face, "idle")

        self.robot.person_pos = [30.0, 30.0]
        self.brain.set_follow_settings(search_angle=15)
        self.brain.bring("pliers")
        self.assertEqual(self.advance(20), {"searching"})
        self.assertEqual(self.brain.state, "FIND_PERSON")
        self.assertEqual(self.brain.cmd, (0, 0))
        self.robot.person_pos = [self.robot.x + 2.5, self.robot.y]
        self.advance(.1)
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertTrue(self.robot.has_locked_recipient())
        self.robot.person_pos = [30.0, 30.0]
        self.assertIn("disappointed", self.advance(20, until="disappointed"))
        self.advance(5)
        self.assertEqual(self.brain.face, "idle")

        self.robot.th = 0.0
        self.robot.person_pos = [self.robot.x + 1.5, self.robot.y]
        self.brain.come()
        self.assertIn("excited", self.advance(1, until="excited"))
        self.advance(5)
        self.assertEqual(self.brain.face, "idle")

    def test_idle_sleep_wake_and_look_reactions(self):
        self.brain.describe()
        self.assertEqual(self.brain.face, "curious")
        self.advance(FACE_SLEEP_AFTER + 0.1)
        self.assertEqual(self.brain.face, "sleepy")

        self.brain.set_listening(True)
        self.assertEqual(self.brain.face, "surprised")
        self.advance(1)
        self.assertEqual(self.brain.face, "listening")
        self.brain.set_listening(False)
        self.assertEqual(self.brain.face, "idle")

    def test_voice_reactions_yield_to_motion_and_expire(self):
        self.brain.set_listening(True)
        self.assertEqual(self.brain.face, "listening")
        self.brain.speak_audio(0.5)
        self.assertEqual(self.brain.face, "speaking")
        self.advance(0.55)
        self.assertEqual(self.brain.face, "listening")

        self.robot.person_pos = [1.65, 1.0]
        self.brain.bring("pliers")
        self.assertIn("picking", self.advance(5, until="picking"))
        self.brain.speak_audio(0.5)
        self.assertEqual(self.brain.face, "picking")
        self.assertIn("holding", self.advance(6, until="holding"))
        self.brain.release()
        self.advance(7)
        self.assertEqual(self.brain.state, "FOLLOW")
        self.assertEqual(self.brain.face, "reverse")
        self.brain.stop()
        self.advance(2)
        self.assertEqual(self.brain.face, "listening")
        self.brain.set_listening(False)
        self.assertEqual(self.brain.face, "idle")


class FaceCursorTests(unittest.TestCase):
    def test_face_cursor_is_fully_transparent(self):
        with patch("pygame.mouse.set_cursor") as set_cursor, patch("pygame.mouse.set_visible") as set_visible:
            hide_face_cursor()
        hotspot, image = set_cursor.call_args.args
        self.assertEqual(hotspot, (0, 0))
        self.assertEqual(pygame.mask.from_surface(image).count(), 0)
        set_visible.assert_called_once_with(True)

    def test_driver_without_a_custom_cursor_uses_native_hiding(self):
        with patch("pygame.mouse.set_cursor", side_effect=pygame.error), patch("pygame.mouse.set_visible") as visible:
            hide_face_cursor()
        visible.assert_called_once_with(False)

    def test_native_wayland_hides_its_cursor_surface(self):
        with (patch("pygame.display.get_init", return_value=True),
              patch("pygame.display.get_driver", return_value="wayland"),
              patch("pygame.mouse.set_cursor"), patch("pygame.mouse.set_visible") as visible):
            hide_face_cursor()
        visible.assert_called_once_with(False)

    def test_fullscreen_prefers_wayland_and_falls_back_if_it_cannot_open(self):
        import os

        calls = []
        screen = object()

        def create(player, fullscreen):
            calls.append(os.environ.get("SDL_VIDEODRIVER"))
            if fullscreen and calls[-1] == "wayland":
                raise pygame.error("Fullscreen unavailable")
            return screen

        with (patch.dict(os.environ, {"WAYLAND_DISPLAY": "wayland-0"}, clear=True),
              patch("face_display.sys.platform", "linux"),
              patch("pygame.display.get_init", return_value=False),
              patch("pygame.display.quit") as quit_display,
              patch("pygame.display.set_caption"), patch("face_display.hide_face_cursor") as hide,
              patch("face_display._create_face_window", side_effect=create)):
            self.assertIs(open_face_screen(Mock(), full=True), screen)
            self.assertNotIn("SDL_VIDEODRIVER", os.environ)
        self.assertEqual(calls, ["wayland", None])
        quit_display.assert_called_once_with()
        hide.assert_called_once_with()

    def test_fullscreen_restores_cursor_on_reentry_and_restore(self):
        with patch("face_display.hide_face_cursor") as hide:
            for event in (pygame.WINDOWENTER, pygame.WINDOWFOCUSGAINED, pygame.WINDOWRESTORED, pygame.WINDOWSHOWN):
                self.assertTrue(face_window_needs_redraw(event, fullscreen=True))
            self.assertEqual(hide.call_count, 4)
            self.assertTrue(face_window_needs_redraw(pygame.WINDOWENTER, fullscreen=False))
            self.assertTrue(face_window_needs_redraw(pygame.WINDOWEXPOSED, fullscreen=True))
            self.assertFalse(face_window_needs_redraw(pygame.MOUSEMOTION, fullscreen=True))
            self.assertEqual(hide.call_count, 4)


class FaceAssetTests(unittest.TestCase):
    def test_every_clip_has_a_distinct_playable_atlas(self):
        manifest = json.loads((ASSETS / "manifest.json").read_text(encoding="utf-8"))
        width, height = manifest["size"]
        columns = manifest["columns"]
        clips = manifest["clips"]
        self.assertEqual((width, height), (320, 192))
        self.assertEqual(manifest["fps"], 10)
        self.assertEqual(set(clips), MOVEMENTS | EMOTIONS)
        self.assertEqual({atlas.stem for atlas in ASSETS.glob("*.png")}, set(clips) | {"overview"})

        sequences = set()
        for clip_id, clip in clips.items():
            with self.subTest(clip=clip_id):
                self.assertTrue(clip["label"].strip())
                group = "movement" if clip_id in MOVEMENTS else "emotion"
                self.assertEqual(clip["group"], group)
                atlas = pygame.image.load(str(ASSETS / f"{clip_id}.png"))
                self.assertEqual(atlas.get_width(), columns * width)
                self.assertEqual(atlas.get_height() % height, 0)
                frames = {}
                for index in set(clip["frames"]):
                    row, column = divmod(index, columns)
                    frame = atlas.subsurface((column * width, row * height, width, height))
                    frames[index] = sha256(pygame.image.tobytes(frame, "RGB")).digest()
                sequence = tuple(frames[index] for index in clip["frames"])
                self.assertGreater(len(set(sequence)), 1, "animation has only one visible frame")
                self.assertNotIn(sequence, sequences, "animation already belongs to another clip")
                sequences.add(sequence)

    def test_player_loops_sequences_and_restarts_at_clip_changes(self):
        manifest = json.loads((ASSETS / "manifest.json").read_text(encoding="utf-8"))
        player = FacePlayer()
        idle = manifest["clips"]["idle"]["frames"]
        searching = manifest["clips"]["searching"]["frames"]

        self.assertEqual(player.frame_at("idle", now=0), ("idle", idle[0]))
        for offset, frame in enumerate(idle * 2):
            self.assertEqual(player.frame_at("idle", now=(offset + 0.25) / player.fps),
                             ("idle", frame))
        self.assertEqual(player.frame_at("searching", now=10), ("searching", searching[0]))
        self.assertEqual(player.frame_at("idle", now=20), ("idle", idle[0]))

    def test_player_only_repaints_static_tiles_when_requested(self):
        player = FacePlayer()
        target = pygame.Surface(tuple(2 * side for side in player.size))

        self.assertTrue(player.draw(target, "idle", now=0))
        self.assertFalse(player.draw(target, "idle", now=0))
        self.assertTrue(player.draw(target, "idle", now=0, force=True))
        self.assertTrue(player.draw(target, "searching", now=0))


if __name__ == "__main__":
    unittest.main()
