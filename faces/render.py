"""Vorrendern der Clanki-Gesichter. Pillow wird nur für den Export benötigt."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageColor, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
SIZE = (320, 192)
FPS = 10
COLUMNS = 4
SCALE = 2
INK = "#101c29"
COVER = "#151f2c"


@dataclass(frozen=True)
class Clip:
    label: str
    color: str
    eyes: str
    mouth: str
    cue: str
    count: int = 12
    rest: int = 0
    look: float = 0
    drift: float = 0
    bob: float = 0
    tilt: float = 0
    blink: bool = False


MOVEMENTS = {
    "searching": Clip("Person suchen", "#79e4ff", "open", "half", "scan", 20, drift=20, blink=True),
    "forward": Clip("Vorwärts fahren", "#a9f6b8", "focus", "smile", "speed", 8, bob=2),
    "reverse": Clip("Rückwärts fahren", "#7eead7", "open", "tense", "reverse", 10, bob=-2),
    "turn_left": Clip("Nach links drehen", "#8abfff", "side", "half", "left", look=-22, drift=3, tilt=-4),
    "turn_right": Clip("Nach rechts drehen", "#8abfff", "side", "half", "right", look=22, drift=3, tilt=4),
    "stopped": Clip("Stopp", "#ff8c9a", "cross", "flat", "stop", 8, 8),
    "light_on": Clip("Licht einschalten", "#ffe394", "wide", "smile", "bulb", 20, bob=1, blink=True),
    "fistbump": Clip("Fistbump anbieten", "#ffb8a4", "wink", "half", "fist", 22, 5,
                     look=5, drift=2, bob=2, tilt=-2),
    "picking": Clip("Werkzeug greifen", "#ffd099", "focus", "tense", "grip", 14, 3, bob=-3),
    "offering": Clip("Werkzeug reichen", "#dac0ff", "arc", "smile", "give", 14, 4, bob=3),
    "releasing": Clip("Loslassen", "#f1b8f1", "open", "grin", "release", 14, 3, bob=-3, blink=True),
}

EMOTIONS = {
    "idle": Clip("Bereit", "#93f4d0", "open", "smile", "idle", 16, 23, bob=1, blink=True),
    "listening": Clip("Zuhören", "#9aeedb", "wide", "flat", "audio", 10, bob=1),
    "speaking": Clip("Sprechen", "#93edf0", "open", "talk", "voice", 14, blink=True),
    "holding": Clip("Auf Bestätigung warten", "#c5bafa", "peek", "half", "pause", 16, 12, bob=1, blink=True),
    "happy": Clip("Froh", "#b9f796", "arc", "grin", "check", 14, 11, bob=3),
    "curious": Clip("Neugierig", "#8bdbff", "peek", "round", "question", 14, 8, look=7, drift=3, tilt=5),
    "excited": Clip("Begeistert", "#ffda82", "star", "grin", "spark", 10, bob=5),
    "surprised": Clip("Überrascht", "#f6b9ff", "wide", "round", "spark", 12, 9, bob=3),
    "confused": Clip("Ratlos", "#d4b8ff", "peek", "zig", "question", 12, 10, drift=6, tilt=-5),
    "worried": Clip("Besorgt", "#ffb398", "worry", "frown", "sweat", 12, 6, drift=3),
    "disappointed": Clip("Enttäuscht", "#a6badc", "low", "frown", "drop", 16, 14, bob=-2, blink=True),
    "sleepy": Clip("Müde", "#96acce", "sleep", "yawn", "sleep", 18, 19, bob=-3),
}


def blend(a, b, t):
    a = ImageColor.getrgb(a) if isinstance(a, str) else a
    b = ImageColor.getrgb(b) if isinstance(b, str) else b
    return tuple(round(left + (right - left) * t) for left, right in zip(a, b))


def pixels(values):
    return tuple(round(value * SCALE) for value in values)


class Canvas:
    def __init__(self, base):
        self.image = base.copy()
        self.draw = ImageDraw.Draw(self.image)

    def pill(self, box, fill, radius=4, outline=None):
        self.draw.rounded_rectangle(pixels(box), radius * SCALE, fill, outline, SCALE)

    def oval(self, box, fill):
        self.draw.ellipse(pixels(box), fill=fill)

    def dot(self, x, y, radius, fill):
        self.oval((x-radius, y-radius, x+radius, y+radius), fill)

    def line(self, points, fill, width=3):
        points = list(points)
        self.draw.line([pixels(point) for point in points], fill, round(width * SCALE), joint="curve")
        for x, y in (points[0], points[-1]):
            self.dot(x, y, width / 2, fill)

    def curve(self, a, b, c, d, fill, width=3):
        points = []
        for i in range(17):
            t = i / 16
            u = 1 - t
            points.append(tuple(u**3*p + 3*u*u*t*q + 3*u*t*t*r + t**3*s
                                for p, q, r, s in zip(a, b, c, d)))
        self.line(points, fill, width)

    def polygon(self, points, fill):
        self.draw.polygon([pixels(point) for point in points], fill=fill)


def make_background():
    base = Image.new("RGB", pixels(SIZE), "#090e16")
    canvas = Canvas(base)
    canvas.pill((7, 7, 313, 185), "#101927", 26, "#293748")
    canvas.pill((13, 13, 307, 179), "#0e1b28", 22, "#1c2a39")
    # Subtile feste Scanlines, außerhalb des animierten Gesichts.
    for y in range(30, 165, 4):
        canvas.line(((24, y), (296, y)), "#111f2e", 0.6)
    for x in (23, 297):
        for y in (24, 168):
            canvas.dot(x, y, 1.8, "#3b4e60")
    return canvas.image


def star(canvas, x, y, radius, color):
    canvas.polygon(((x, y-radius), (x+radius*.30, y-radius*.30), (x+radius, y),
                    (x+radius*.30, y+radius*.30), (x, y+radius), (x-radius*.30, y+radius*.30),
                    (x-radius, y), (x-radius*.30, y-radius*.30)), color)


def draw_eye(canvas, clip, side, x, y, look, blink):
    color = clip.color
    dim = blend(color, INK, .74)
    if clip.eyes == "cross":
        for sign in (-1, 1):
            canvas.line(((x-16, y-15*sign), (x+16, y+15*sign)), color, 8)
        return
    if clip.eyes == "star":
        star(canvas, x, y, 24 + blink*5, color)
        star(canvas, x, y, 8, blend(color, "#ffffff", .58))
        return
    if clip.eyes == "arc" or (clip.eyes == "wink" and side == -1):
        canvas.curve((x-21, y+7), (x-14, y-20), (x+14, y-20), (x+21, y+7), color, 8)
        return
    if clip.eyes == "sleep" or blink < .13:
        canvas.curve((x-19, y), (x-7, y+10), (x+7, y+10), (x+19, y), color, 5)
        return

    heights = {"open": 44, "wide": 57, "focus": 30, "side": 42, "peek": 39, "low": 24, "worry": 36,
               "wink": 41}
    height = heights[clip.eyes]
    if clip.eyes == "peek":
        height += 12 * side
    if clip.eyes == "side":
        height += 6 * (1 if look * side > 0 else -1)
    height *= blink
    width = 48 if clip.eyes == "wide" else 45
    top, bottom = y-height/2, y+height/2
    canvas.pill((x-width/2-3, top-3, x+width/2+3, bottom+3), dim, min(18, height/2+3))
    canvas.pill((x-width/2, top, x+width/2, bottom), color, min(15, height/2))
    if clip.eyes == "focus":
        canvas.polygon(((x+side*24, top-2), (x-side*20, top-2), (x-side*20, top+8)), "#0e1b28")
    if clip.eyes == "low":
        canvas.line(((x-19, top-1), (x+19, top-1)), "#0e1b28", 5)
    px = x + look * .51
    py = y + (4 if clip.cue in ("grip", "drop") else -4 if clip.cue == "bulb" else 0)
    size = min(9, height * .27)
    canvas.pill((px-size*.80, py-size, px+size*.80, py+size), INK, size*.64)
    if size > 5:
        canvas.dot(px-1.6, py-2.8, 1.7, blend(color, "#ffffff", .68))

    if clip.eyes == "worry":
        canvas.line(((x-side*15, top-8), (x+side*12, top-3)), color, 3)
    if clip.eyes == "peek":
        canvas.line(((x-13, top-7-side*2), (x+11, top-7+side*2)), dim, 3)


def draw_mouth(canvas, clip, x, y, phase):
    color, style = clip.color, clip.mouth
    if style == "smile":
        canvas.curve((x-19, y-4), (x-9, y+10), (x+9, y+10), (x+19, y-4), color, 4.5)
    elif style == "half":
        direction = -1 if clip.look < 0 else 1
        canvas.curve((x-13*direction, y+1), (x+2*direction, y+5),
                     (x+11*direction, y+2), (x+16*direction, y-4), color, 4)
    elif style == "grin":
        canvas.pill((x-21, y-6, x+21, y+11), color, 8)
        canvas.line(((x-13, y-1), (x+13, y-1)), blend(color, "#ffffff", .7), 3)
    elif style in ("round", "talk", "yawn"):
        height = {"round": 8, "talk": 3+7*abs(math.sin(phase*3.5)), "yawn": 3+6*math.sin(phase/2)**2}[style]
        width = 8 if style == "round" else 11 + 3*math.sin(phase*2)
        canvas.oval((x-width, y-height, x+width, y+height), color)
        if height > 5:
            canvas.oval((x-width+3, y-height+3, x+width-3, y+height-3), INK)
    elif style == "frown":
        canvas.curve((x-13, y+4), (x-8, y-6), (x+8, y-6), (x+13, y+4), color, 3.8)
    elif style == "zig":
        canvas.line(((x-15, y+2), (x-6, y-3), (x+2, y+2), (x+12, y-1)), color, 3.6)
    else:
        width = 20 if style == "tense" else 13
        canvas.line(((x-width, y), (x+width, y)), color, 4)
        if style == "tense":
            canvas.line(((x+width, y-3), (x+width, y+3)), color, 3)


def draw_signal(canvas, clip, i):
    cue, color = clip.cue, clip.color
    phase = math.tau*i/clip.count
    wave = (1 + math.cos(phase)) / 2
    muted = blend(color, INK, .70)
    if cue in ("left", "right"):
        direction = -1 if cue == "left" else 1
        tip = 49 if direction < 0 else 271
        for n in range(2):
            x = tip - direction*(n*10+(i*16//clip.count)%8)
            canvas.line(((x-direction*6, 79), (x, 85), (x-direction*6, 91)), color if n == 0 else muted, 3)
    elif cue == "bulb":
        canvas.dot(160, 38, 13 + 2*wave, blend(color, INK, .89))
        canvas.dot(160, 37, 9.5, color)
        canvas.polygon(((152, 41), (168, 41), (164, 49), (156, 49)), color)
        canvas.line(((157, 38), (160, 41), (163, 38)), "#ac6d36", 1.5)
        canvas.line(((160, 41), (160, 47)), "#ac6d36", 1.5)
        canvas.line(((156, 51), (164, 51)), "#ffbd80", 2)
        canvas.line(((158, 54), (162, 54)), "#d19e72", 1.8)
        for degrees in (-180, -135, -90, -45, 0):
            dx, dy = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
            outer = 18 + 2*wave
            canvas.line(((160 + 15*dx, 37 + 15*dy), (160 + outer*dx, 37 + outer*dy)),
                        blend("#b7864e", color, .4 + .6*wave), 1.8)
    elif cue == "fist":
        # Eine einzelne Roboterfaust bleibt ausgestreckt, bis die Einladung endet.
        x, y = 258 + 3*wave, 120 - 2*wave
        canvas.pill((x-9, y-5, x+3, y+7), muted, 3)
        canvas.pill((x-13, y-7, x-6, y+9), color, 3)
        canvas.pill((x, y-10, x+20, y+10), "#ee927f", 6)
        for n, length in enumerate((16, 20, 19, 15)):
            top = y - 10 + n*5
            canvas.pill((x+8, top, x+length, top+4), "#ffe2cc", 2)
        canvas.curve((x+2, y), (x+1, y-8), (x+5, y-13), (x+11, y-12), color, 4)
    elif cue in ("speed", "reverse"):
        for side in (-1, 1):
            for n in range(3):
                offset = (i*18//clip.count + n*6) % 18
                y = 81 + offset*(1 if cue == "speed" else -1)
                x = 160 + side*(111 + offset/4)
                canvas.line(((x-4, y), (x+4, y)), blend(muted, color, offset/22), 2)
    elif cue in ("audio", "voice"):
        for x in (48, 272):
            for n in (-1, 0, 1):
                height = 3 + (8 if n == 0 else 5) * abs(math.sin(phase*2+n*.9+x))
                canvas.line(((x+n*6, 87-height), (x+n*6, 87+height)), color if n == 0 else muted, 2.5)
    elif cue == "scan":
        canvas.line(((124, 37), (196, 37)), muted, 2)
        canvas.dot(160 + 32*math.sin(phase), 37, 3.3, color)
        for x in (48, 272):
            canvas.line(((x, 79), (x, 90)), muted, 2)
    elif cue in ("grip", "give", "release"):
        gap = 7 + 7*wave
        for side in (-1, 1):
            x = 160 + side*gap
            canvas.line(((x+side*3, 41), (x, 41), (x, 35), (x+side*3, 35)), color, 2)
        if cue != "release":
            canvas.pill((156, 35, 164, 41), muted, 1.5)
        if cue == "give":
            star(canvas, 255, 60, 4+4*wave, color)
    elif cue == "stop":
        power = blend(muted, color, .53+.47*wave)
        for x in (47, 273):
            canvas.pill((x-5, 82, x+5, 92), power, 2)
    elif cue == "pause":
        for x in (157, 163):
            canvas.line(((x, 34), (x, 42)), blend(muted, color, .4+.6*wave), 2.4)
    elif cue in ("check", "spark"):
        for side in (-1, 1):
            x = 160 + side*105
            star(canvas, x, 66 + 6*side, 4+5*(wave if side == 1 else 1-wave), color)
        if cue == "check":
            canvas.line(((154, 38), (158, 42), (166, 33)), color, 2.5)
    elif cue == "question":
        y = 63 + 4*wave
        canvas.curve((245, y-5), (245, y-12), (259, y-12), (254, y-3), color, 2.5)
        canvas.line(((254, y-3), (250, y+1)), color, 2.5)
        canvas.dot(250, y+6, 1.5, color)
    elif cue in ("sweat", "drop"):
        x, y = 251, 66 + (11 if cue == "sweat" else 26)*wave
        canvas.oval((x-3.5, y, x+3.5, y+7), color)
        canvas.polygon(((x-3, y+2), (x, y-5), (x+3, y+2)), color)
    elif cue == "sleep":
        x, y = 236, 66 - 17*wave
        for n in range(2):
            canvas.line(((x+n*12, y-n*8), (x+7+n*12, y-n*8),
                         (x+n*12, y+6-n*8), (x+7+n*12, y+6-n*8)), blend(muted, color, .5+.5*wave), 1.7)
    else:
        canvas.pill((149, 36, 171, 40), blend(muted, color, .27+.56*wave), 2)


def render_frame(background, clip, index):
    canvas = Canvas(background)
    phase = math.tau*index/clip.count
    drift = clip.look + clip.drift*math.sin(phase)
    lift = -clip.bob*(1-math.cos(phase))
    blink = 1.0
    if clip.blink and index >= clip.count-4:
        blink = (1, .52, .06, .62)[index-(clip.count-4)]
    draw_signal(canvas, clip, index)
    for side in (-1, 1):
        x = 160 + 53*side + drift*.46
        y = 92 + lift + side*clip.tilt
        draw_eye(canvas, clip, side, x, y, drift, (1+.3*math.sin(phase)) if clip.eyes == "star" else blink)
        cheek = blend(clip.color, INK, .52 if clip.mouth == "grin" else .76)
        canvas.pill((x-7, y+33, x+7, y+36), cheek, 2)
    draw_mouth(canvas, clip, 160+drift*.25, 143+lift*.7, phase)
    return canvas.image.resize(SIZE, Image.Resampling.LANCZOS)


def export_atlas(name, frames):
    w, h = SIZE
    rows = math.ceil(len(frames) / COLUMNS)
    atlas = Image.new("RGB", (w*COLUMNS, h*rows), "#090e16")
    for i, frame in enumerate(frames):
        atlas.paste(frame, (i%COLUMNS*w, i//COLUMNS*h))
    atlas.quantize(colors=96, dither=Image.Dither.NONE).save(HERE / f"{name}.png", optimize=True)


def preview_fonts():
    for regular, bold in (
        ("DejaVuSans.ttf", "DejaVuSans-Bold.ttf"),
        ("segoeui.ttf", "segoeuib.ttf"),
        ("Arial.ttf", "Arial Bold.ttf"),
    ):
        try:
            return {size: ImageFont.truetype(bold if size in (32, 69) else regular, size)
                    for size in (16, 21, 24, 32, 69)}
        except OSError:
            continue
    raise SystemExit("Für die Vorschau wird DejaVu Sans, Segoe UI oder Arial benötigt.")


def export_overview(rendered, fonts):
    w, h = 1328, 1510
    sheet = Image.new("RGB", (w, h), "#0b121c")
    draw = ImageDraw.Draw(sheet)
    draw.text((40, 26), "Clanki", font=fonts[69], fill="#eafbfa")
    draw.text((45, 114), "Gesichter für den Werkstatt-Roboter", font=fonts[24], fill="#a2bcc8")
    draw.line((42, 163, w-42, 163), fill="#2b4853", width=2)
    for group, heading, top in ((MOVEMENTS, "Aktionen & Gesten", 188), (EMOTIONS, "Stimmung & Dialog", 852)):
        draw.text((42, top), heading, font=fonts[32], fill="#a8f4d9")
        for n, (name, clip) in enumerate(group.items()):
            x = 42 + (n%4)*312
            y = top + 60 + (n//4)*194
            draw.rounded_rectangle((x, y, x+300, y+182), radius=13, fill=COVER, outline="#293748")
            frame = rendered[name][0 if name in ("searching", "stopped", "turn_left", "turn_right") else 2]
            sheet.paste(frame.resize((256, 154), Image.Resampling.LANCZOS), (x+22, y+1))
            draw.text((x+22, y+157), clip.label, font=fonts[16], fill="#e3eeed")
    sheet.save(HERE / "overview.png", optimize=True)


def export_preview(rendered, clips, manifest, fonts):
    order = (
        "idle", "sleepy", "surprised", "listening", "speaking", "curious",
        "searching", "turn_left", "turn_right", "forward", "reverse", "stopped",
        "worried", "disappointed", "confused", "excited", "light_on", "picking",
        "offering", "holding", "releasing", "fistbump", "happy",
    )
    template = Image.new("RGB", (360, 248), "#0b121c")
    draw = ImageDraw.Draw(template)
    draw.text((20, 7), "Clanki", font=fonts[21], fill="#eafbfa")
    draw.line((100, 26, 340, 26), fill="#263e4d", width=1)
    palette_sample = Image.new("RGB", (320, 192*len(order)))
    for i, name in enumerate(order):
        palette_sample.paste(rendered[name][0], (0, 192*i))
    palette = palette_sample.quantize(colors=224)
    images = []
    for name in order:
        base = template.copy()
        ImageDraw.Draw(base).text((21, 225), clips[name].label, font=fonts[16], fill="#bdd5e1")
        sequence = manifest[name]["frames"]
        for position in range(max(FPS*2, len(sequence))):
            image = base.copy()
            image.paste(rendered[name][sequence[position % len(sequence)]], (20, 35))
            images.append(image.quantize(palette=palette, dither=Image.Dither.NONE))
    images[0].save(HERE / "preview.gif", save_all=True, append_images=images[1:],
                   duration=1000//FPS, loop=0, optimize=True)


def main():
    fonts = preview_fonts()
    background = make_background()
    clips = MOVEMENTS | EMOTIONS
    manifest = {}
    rendered = {}
    for name, clip in clips.items():
        frames = [render_frame(background, clip, i) for i in range(clip.count)]
        export_atlas(name, frames)
        rendered[name] = frames
        manifest[name] = {
            "label": clip.label,
            "group": "movement" if name in MOVEMENTS else "emotion",
            "frames": [0]*clip.rest + list(range(clip.count)),
        }
    data = {"size": SIZE, "fps": FPS, "columns": COLUMNS, "clips": manifest}
    (HERE / "manifest.json").write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    export_overview(rendered, fonts)
    export_preview(rendered, clips, manifest, fonts)


if __name__ == "__main__":
    main()
