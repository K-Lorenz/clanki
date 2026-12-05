"""Vorgefertigte Clanki-Gesichter abspielen, ohne Kamera oder Roboter."""
import argparse
from collections import OrderedDict
import json
from pathlib import Path
import time

import pygame

from emote_audio import EmoteAudio

FACE_ASSETS = Path(__file__).with_name("faces")
ATLAS_CACHE_SIZE = 4


class FacePlayer:
    def __init__(self, path=FACE_ASSETS):
        self.path = Path(path)
        manifest = json.loads((self.path / "manifest.json").read_text(encoding="utf-8"))
        self.size = tuple(manifest["size"])
        self.fps = manifest["fps"]
        self.columns = manifest["columns"]
        self.clips = manifest["clips"]
        self._atlases = OrderedDict()
        self._clip = None
        self._started_at = 0.0
        self._painted = None
        self._tile_buffer = None
        self._scaled = None
        self._scaled_key = None

    def frame_at(self, clip, now=None):
        """Aktiven Clip und Kachel bestimmen. Ein Clipwechsel beginnt bei Bild 0."""
        now = time.monotonic() if now is None else now
        clip = clip if clip in self.clips else "idle"
        if clip != self._clip:
            self._clip, self._started_at = clip, now
        frames = self.clips[clip]["frames"]
        tick = int(max(0.0, now - self._started_at) * self.fps)
        return clip, frames[tick % len(frames)]

    def _tile(self, frame):
        clip, index = frame
        atlas = self._atlases.get(clip)
        if atlas is None:
            atlas = pygame.image.load(self.path / f"{clip}.png")
            self._atlases[clip] = atlas
            if len(self._atlases) > ATLAS_CACHE_SIZE:
                self._atlases.popitem(last=False)
        else:
            self._atlases.move_to_end(clip)
        row, column = divmod(index, self.columns)
        width, height = self.size
        return atlas, pygame.Rect(column * width, row * height, width, height)

    def draw(self, target, clip, bounds=None, *, now=None, force=False):
        """Ein Bild blitten, falls sich Kachel oder Ziel ändern."""
        frame = self.frame_at(clip, now)
        area = target.get_rect() if bounds is None else pygame.Rect(bounds)
        paint_key = target, area, frame
        if not force and paint_key == self._painted:
            return False
        dest = pygame.Rect((0, 0), self.size).fit(area)
        if not dest.width or not dest.height:
            return False
        if dest != area:
            target.fill((0, 0, 0), area)
        if dest.size == self.size:
            atlas, tile = self._tile(frame)
            target.blit(atlas, dest, tile)
        else:
            scaled_key = frame, dest.size
            if scaled_key != self._scaled_key:
                if self._tile_buffer is None:
                    self._tile_buffer = pygame.Surface(self.size, depth=32)
                atlas, tile = self._tile(frame)
                self._tile_buffer.blit(atlas, (0, 0), tile)
                if self._scaled is None or self._scaled.get_size() != dest.size:
                    self._scaled = pygame.transform.scale(self._tile_buffer, dest.size)
                else:
                    pygame.transform.scale(self._tile_buffer, dest.size, self._scaled)
                self._scaled_key = scaled_key
            target.blit(self._scaled, dest)
        self._painted = paint_key
        return True


def open_face_screen(player, full=False):
    pygame.display.init()
    if full:
        # SDL skaliert das kleine Bild auf den Monitor und behält das Format bei.
        try:
            screen = pygame.display.set_mode(player.size, pygame.SCALED | pygame.FULLSCREEN)
        except pygame.error:
            screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
        pygame.mouse.set_visible(False)
    else:
        screen = pygame.display.set_mode(tuple(2 * side for side in player.size))
    pygame.display.set_caption("Clanki")
    return screen


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clip", default="idle", help="Startclip (siehe --list)")
    parser.add_argument("--full", action="store_true", help="Im Vollbild starten")
    parser.add_argument("--list", action="store_true", help="Alle Clips anzeigen")
    parser.epilog = "Links/rechts wechseln den Clip, Leertaste zeigt den nächsten, Escape beendet."
    args = parser.parse_args()
    player = FacePlayer()
    if args.list:
        for clip, info in player.clips.items():
            print(f"{clip:<20} {info['label']}")
        return
    if args.clip not in player.clips:
        parser.error(f"Unbekannter Clip {args.clip!r}. Alle Clips stehen unter --list.")

    screen = open_face_screen(player, full=args.full)
    with EmoteAudio() as audio:
        preview(player, screen, args.clip, audio)


def preview(player, screen, start_clip, audio):
    clips = list(player.clips)
    index = clips.index(start_clip)
    clock = pygame.time.Clock()
    shown_clip = None
    try:
        while True:
            refresh = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return
                if event.type == pygame.WINDOWEXPOSED:
                    refresh = True
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        return
                    if event.key in (pygame.K_LEFT, pygame.K_RIGHT, pygame.K_SPACE):
                        index = (index + (-1 if event.key == pygame.K_LEFT else 1)) % len(clips)
            clip = clips[index]
            if clip != shown_clip:
                pygame.display.set_caption(f"Clanki · {player.clips[clip]['label']}")
                audio.face(clip, preview=True)
                shown_clip = clip
            if player.draw(screen, clip, force=refresh):
                pygame.display.flip()
            clock.tick(30)
    finally:
        pygame.display.quit()


if __name__ == "__main__":
    main()
