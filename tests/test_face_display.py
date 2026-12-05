import json
import unittest
from unittest.mock import patch
from hashlib import sha256
from pathlib import Path

import pygame

from face_display import FacePlayer


ASSETS = Path(__file__).resolve().parents[1] / "faces"
MOVEMENTS = {
    "searching", "forward", "reverse", "turn_left", "turn_right", "stopped",
    "light_on", "fistbump", "picking", "offering", "releasing",
}
EMOTIONS = {
    "idle", "listening", "speaking", "holding", "happy", "curious", "excited",
    "surprised", "confused", "worried", "disappointed", "sleepy",
}


class FaceAssetTests(unittest.TestCase):
    def test_hot_frames_reuse_scaled_surfaces_and_resize_starts_new_cache(self):
        player = FacePlayer()
        target = pygame.Surface((640, 384))
        with patch("face_display.pygame.transform.scale", wraps=pygame.transform.scale) as scale:
            player.draw(target, "forward", now=0)
            for index in range(8):
                player.draw(target, "forward", now=(index + .01) / 10)
            warm_count = scale.call_count
            self.assertEqual(warm_count, 8)
            for index in range(8, 24):
                player.draw(target, "forward", now=(index + .01) / 10)
            self.assertEqual(scale.call_count, warm_count)
            player.draw(target, "forward", (0, 0, 480, 288), now=2.4)
            self.assertEqual(scale.call_count, warm_count + 1)

    def test_bounded_scaled_cache_reuses_one_scratch_surface(self):
        player = FacePlayer()
        target = pygame.Surface((640, 384))
        frame_bytes = target.get_pitch() * target.get_height()
        with patch("face_display.FRAME_CACHE_BYTES", frame_bytes * 3):
            player.draw(target, "forward", now=0)
            for index in range(8):
                player.draw(target, "forward", now=(index + .01) / 10)
            self.assertEqual(len(player._frames), 2)
            scratch = player._scratch
            for index in range(8, 16):
                player.draw(target, "forward", now=(index + .01) / 10)
            self.assertIsNotNone(scratch)
            self.assertIs(player._scratch, scratch)

    def test_expose_restores_letterbox_and_pixels_after_external_clear(self):
        player = FacePlayer()
        target = pygame.Surface((400, 400))
        player.draw(target, "speaking", now=0)
        expected = target.copy()
        target.fill((32, 127, 220))
        self.assertTrue(player.draw(target, "speaking", now=0, force=True))
        self.assertEqual(pygame.image.tobytes(target, "RGB"), pygame.image.tobytes(expected, "RGB"))

    def test_wifi_badge_overlays_each_face_and_clears_on_reconnect(self):
        player = FacePlayer()
        target = pygame.Surface(player.size)
        badge = pygame.Rect(284, 12, 24, 24)
        for clip in MOVEMENTS | EMOTIONS:
            with self.subTest(clip=clip):
                player.draw(target, clip, now=0)
                base = target.copy()
                self.assertTrue(player.draw(target, clip, now=0, hotspot_connected=False))
                self.assertNotEqual(pygame.image.tobytes(target.subsurface(badge), "RGB"),
                                    pygame.image.tobytes(base.subsurface(badge), "RGB"))
                restored = target.copy()
                restored.blit(base, badge, badge)
                self.assertEqual(pygame.image.tobytes(restored, "RGB"), pygame.image.tobytes(base, "RGB"))
                self.assertFalse(player.draw(target, clip, now=0, hotspot_connected=False))
                self.assertTrue(player.draw(target, clip, now=0, hotspot_connected=True))
                self.assertEqual(pygame.image.tobytes(target, "RGB"), pygame.image.tobytes(base, "RGB"))
                self.assertFalse(player.draw(target, clip, now=0, hotspot_connected=None))

    def test_wifi_badge_scales_with_face_and_preserves_animation_time(self):
        player = FacePlayer()
        baseline = FacePlayer()
        target = pygame.Surface((820, 660))
        clean = target.copy()
        bounds = pygame.Rect(30, 40, 640, 520)
        # 640 × 384 Gesicht, mit je 68 Pixeln Letterbox im Rechteck.
        badge = pygame.Rect(598, 132, 48, 48)
        for now, connected in ((0, True), (0.25, False), (0.55, False), (0.85, True)):
            baseline.draw(clean, "speaking", bounds, now=now)
            player.draw(target, "speaking", bounds, now=now, hotspot_connected=connected)
            observed = target.copy()
            if not connected:
                self.assertNotEqual(pygame.image.tobytes(observed.subsurface(badge), "RGB"),
                                    pygame.image.tobytes(clean.subsurface(badge), "RGB"))
                observed.blit(clean, badge, badge)
            self.assertEqual(pygame.image.tobytes(observed, "RGB"), pygame.image.tobytes(clean, "RGB"))

    def test_every_clip_has_a_distinct_playable_atlas(self):
        manifest = json.loads((ASSETS / "manifest.json").read_text(encoding="utf-8"))
        width, height = manifest["size"]
        columns = manifest["columns"]
        clips = manifest["clips"]
        self.assertEqual((width, height), (320, 192))
        self.assertEqual(manifest["fps"], 10)
        self.assertEqual(set(clips), MOVEMENTS | EMOTIONS)

        sequences = set()
        for clip_id, clip in clips.items():
            with self.subTest(clip=clip_id):
                self.assertTrue(clip["label"].strip())
                self.assertEqual(clip["group"], "movement" if clip_id in MOVEMENTS else "emotion")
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
