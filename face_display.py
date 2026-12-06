"""Vorgefertigte Clanki-Gesichter abspielen, ohne Kamera oder Roboter."""
import argparse
from collections import OrderedDict
import json
import math
import os
from pathlib import Path
import sys
import time

import pygame

from emote_audio import EmoteAudio

FACE_ASSETS = Path(__file__).with_name("faces")
ATLAS_CACHE_SIZE = 4
FRAME_CACHE_BYTES = 16 * 1024 * 1024  # nur der aktuelle Clip, einschließlich Ausgabepuffer
CURSOR_REFRESH_EVENTS = {
    pygame.WINDOWENTER, pygame.WINDOWSHOWN, pygame.WINDOWRESTORED, pygame.WINDOWFOCUSGAINED,
}


def wifi_off_icon():
    """Ein durchgestrichenes WLAN-Piktogramm mit transparentem Hintergrund."""
    scale = 4
    size = 24
    red = (255, 87, 95)
    icon = pygame.Surface((size * scale, size * scale), pygame.SRCALPHA)
    center = (12 * scale, 20 * scale)
    for radius in (16, 11, 6):
        bounds = pygame.Rect(0, 0, 2 * radius * scale, 2 * radius * scale)
        bounds.center = center
        pygame.draw.arc(icon, red, bounds, math.pi / 4, 3 * math.pi / 4, 2 * scale)
    pygame.draw.circle(icon, red, center, 2 * scale)
    start, end = (3 * scale, 3 * scale), (21 * scale, 21 * scale)
    pygame.draw.line(icon, (0, 0, 0, 0), start, end, 5 * scale)
    pygame.draw.line(icon, red, start, end, 2 * scale)
    return pygame.transform.smoothscale(icon, (size, size))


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
        self._frame_layout = None
        self._frames = {}
        self._cache_count = 0
        self._scratch = self._scratch_index = None
        self._wifi_off = wifi_off_icon()
        self._scaled_wifi_off = self._wifi_off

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

    def _prepared_frame(self, frame, size):
        clip, index = frame
        layout = clip, size
        if self._frame_layout != layout:
            self._frames.clear()
            self._scratch = self._scratch_index = None
            self._frame_layout = layout
            capacity = FRAME_CACHE_BYTES // (size[0] * size[1] * 4)
            # Lange Clips behalten die ersten Kacheln fest und teilen sich für den Rest
            # einen Puffer. Ein rotierender Cache würde sonst bei jeder Schleife alle verdrängen.
            count = max(self.clips[clip]["frames"]) + 1
            self._cache_count = count if count <= capacity else max(0, capacity - 1)
        if index in self._frames:
            return self._frames[index]
        if index == self._scratch_index:
            return self._scratch
        keep = index < self._cache_count
        result = None if keep else self._scratch
        atlas, tile = self._tile(frame)
        if result is None:
            result = pygame.Surface(size, depth=32)
        if size == self.size:
            result.blit(atlas, (0, 0), tile)
        else:
            if self._tile_buffer is None:
                self._tile_buffer = pygame.Surface(self.size, depth=32)
            self._tile_buffer.blit(atlas, (0, 0), tile)
            pygame.transform.scale(self._tile_buffer, size, result)
        if keep:
            self._frames[index] = result
        else:
            self._scratch, self._scratch_index = result, index
        return result

    def draw(self, target, clip, bounds=None, *, now=None, force=False, hotspot_connected=None):
        """Aktuelles Gesicht und bei bestätigter Trennung das WLAN-Symbol zeichnen."""
        frame = self.frame_at(clip, now)
        area = target.get_rect() if bounds is None else pygame.Rect(bounds)
        offline = hotspot_connected is False
        paint_key = target, area, frame, offline
        if not force and paint_key == self._painted:
            return False
        dest = pygame.Rect((0, 0), self.size).fit(area)
        if not dest.width or not dest.height:
            return False
        same_area = self._painted is not None and target is self._painted[0] and area == self._painted[1]
        if dest != area and (force or not same_area):
            target.fill((0, 0, 0), area)
        target.blit(self._prepared_frame(frame, dest.size), dest)
        if offline:
            ratio = dest.width / self.size[0]
            side = max(1, round(self._wifi_off.get_width() * ratio))
            if self._scaled_wifi_off.get_width() != side:
                self._scaled_wifi_off = pygame.transform.scale(self._wifi_off, (side, side))
            inset = round(12 * ratio)
            target.blit(self._scaled_wifi_off, (dest.right - inset - side, dest.top + inset))
        self._painted = paint_key
        return True


def hide_face_cursor():
    """Ein transparenter Cursor bleibt auch bei erneuter Zuweisung durch den Fenstermanager unsichtbar."""
    cursor = pygame.Surface((8, 8), pygame.SRCALPHA)
    cursor.fill((0, 0, 0, 0))
    try:
        pygame.mouse.set_cursor((0, 0), cursor)
    except pygame.error:  # z. B. SDL ohne eigenen Farbcursor
        pygame.mouse.set_visible(False)
    else:
        native_wayland = pygame.display.get_init() and pygame.display.get_driver() == "wayland"
        # Wayland kann den Cursor direkt am Compositor ausblenden. X11 erhält die transparente Fläche.
        pygame.mouse.set_visible(not native_wayland)


def face_window_needs_redraw(event_type, *, fullscreen):
    if event_type in CURSOR_REFRESH_EVENTS:
        if fullscreen:
            hide_face_cursor()
        return True
    return event_type in (pygame.WINDOWEXPOSED, pygame.WINDOWSIZECHANGED)


def _create_face_window(player, fullscreen):
    pygame.display.init()
    if fullscreen:
        # SDL skaliert das kleine Bild auf den Monitor und behält das Format bei.
        try:
            return pygame.display.set_mode(player.size, pygame.SCALED | pygame.FULLSCREEN)
        except pygame.error:
            return pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    return pygame.display.set_mode(tuple(2 * side for side in player.size))


def open_face_screen(player, full=False):
    screen = None
    if (full and sys.platform.startswith("linux") and os.environ.get("WAYLAND_DISPLAY")
            and "SDL_VIDEODRIVER" not in os.environ and not pygame.display.get_init()):
        # Das Gesicht gehört direkt zum Wayland-Desktop und muss seinen Cursor nicht über Xwayland setzen.
        os.environ["SDL_VIDEODRIVER"] = "wayland"
        try:
            screen = _create_face_window(player, full)
        except pygame.error:
            pygame.display.quit()
        finally:
            os.environ.pop("SDL_VIDEODRIVER", None)
    if screen is None:
        screen = _create_face_window(player, full)
    if full:
        hide_face_cursor()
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

    clips = list(player.clips)
    index = clips.index(args.clip)
    screen = open_face_screen(player, full=args.full)
    with EmoteAudio() as audio:
        preview(player, screen, index, audio, fullscreen=args.full)


def preview(player, screen, index, audio, *, fullscreen=False):
    clips = list(player.clips)
    clock = pygame.time.Clock()
    shown_clip = None
    try:
        while True:
            refresh = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return
                if face_window_needs_redraw(event.type, fullscreen=fullscreen):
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
            clock.tick(player.fps)
    finally:
        pygame.display.quit()


if __name__ == "__main__":
    main()
