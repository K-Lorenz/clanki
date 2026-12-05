"""2D-Simulation: `uv run sim.py` (nur Tastatur), `--voice` (Sprache), `--cam SRC` (echte Tischkamera).

Mit --cam kommen die Werkzeuge auf dem Tisch aus der echten Erkennung statt aus Fantasiewerten.

Maus links ziehen = Person bewegen, rechts klicken = Hindernis setzen/entfernen.
"""
import math
import sys
import threading

import pygame

from brain import Brain
from emote_audio import EmoteAudio
from face_display import FacePlayer
from robot import TOOLS, FakeRobot

S = 100  # Pixel pro Meter
KEYS = "1-6 Werkzeug holen  C komm her  H hab's  S stopp  R Tisch neu  T Tischhöhe  Leertaste reden"


def main():
    with EmoteAudio() as audio:
        run(audio)


def run(audio):
    robot = FakeRobot()
    log = []
    voice = None

    def say(text):
        print(text)
        log.append(text)
        if voice:
            voice.report(text)

    brain = Brain(robot, say=say)
    if "--voice" in sys.argv:
        from voice import Voice
        voice = Voice(brain, audio=audio, log=lambda t: (print(t), log.append(t)))
        voice.start()

    cam = {"frame": None}
    if "--cam" in sys.argv or "--image" in sys.argv:
        threading.Thread(target=watch_table, args=(robot, cam), daemon=True).start()

    pygame.display.init()
    pygame.font.init()
    room_w, room_h = int(robot.ROOM[0] * S), int(robot.ROOM[1] * S)
    screen = pygame.display.set_mode((room_w + 320, room_h + 30))
    pygame.display.set_caption("Clanki Sim")
    face = FacePlayer()
    face_box = pygame.Rect(room_w + 10, 10, 300, 180)
    font = pygame.font.SysFont("monospace", 14)
    clock = pygame.time.Clock()
    to_px = lambda x, y: (int(x * S), int(room_h - y * S))
    to_m = lambda px, py: (px / S, (room_h - py) / S)
    levels = ["low", "grab", "handover"]

    while True:
        dt = clock.tick(30) / 1000
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                return
            if e.type == pygame.MOUSEBUTTONDOWN and e.button == 3 and e.pos[0] < room_w:
                mx, my = to_m(*e.pos)
                near = [o for o in robot.obstacles if math.hypot(o[0] - mx, o[1] - my) < o[2]]
                if near:
                    robot.obstacles.remove(near[0])
                else:
                    robot.obstacles.append((mx, my, 0.3))
            if e.type == pygame.KEYDOWN:
                k = e.unicode.lower()
                if k and k in "123456":
                    say(brain.bring(TOOLS[int(k) - 1]))
                elif k == "c":
                    say(brain.come())
                elif k == "h":
                    brain.release()
                elif k == "s":
                    say(brain.stop())
                elif k == "r":
                    robot.on_table = FakeRobot().on_table
                elif k == "t":
                    say(brain.set_table(levels[(levels.index(robot.level) + 1) % 3]))
                elif k == " " and voice:
                    voice.wake()
        if pygame.mouse.get_pressed()[0] and pygame.mouse.get_pos()[0] < room_w:
            robot.person_pos = list(to_m(*pygame.mouse.get_pos()))

        brain.tick(dt)
        robot.step(dt)

        # --- Raum ---
        screen.fill((24, 24, 28))
        pygame.draw.rect(screen, (40, 40, 46), (0, 0, room_w, room_h))
        for a, d in robot.scan():
            pygame.draw.line(screen, (70, 40, 40), to_px(robot.x, robot.y),
                             to_px(robot.x + d * math.cos(robot.th + a), robot.y + d * math.sin(robot.th + a)))
        for cx, cy, r in robot.obstacles:
            pygame.draw.circle(screen, (120, 120, 130), to_px(cx, cy), int(r * S))
        for side in (-1, 1):  # Kamera-Sichtfeld
            a = robot.th + side * robot.CAM_FOV / 2
            pygame.draw.line(screen, (60, 90, 60), to_px(robot.x, robot.y),
                             to_px(robot.x + 6 * math.cos(a), robot.y + 6 * math.sin(a)))
        pygame.draw.circle(screen, (230, 180, 60), to_px(*robot.person_pos), 25)
        seen = robot.person() is not None
        pygame.draw.circle(screen, (80, 160, 230), to_px(robot.x, robot.y), int(robot.RADIUS * S))
        pygame.draw.line(screen, (255, 255, 255), to_px(robot.x, robot.y),
                         to_px(robot.x + 0.4 * math.cos(robot.th), robot.y + 0.4 * math.sin(robot.th)), 3)

        # --- Seitenleiste ---
        clip = brain.face
        audio.face(clip)
        face.draw(screen, clip, face_box, force=True)
        x0 = face_box.x
        lines = [f"{brain.state} · Person: {'ja' if seen else 'nein'}",
                 f"Tisch: {robot.level}", f"Arm: {robot.arm} {robot.holding or ''}",
                 f"v={robot.v:.2f} m/s  w={robot.w:.2f}", "Tisch (Draufsicht):"]
        details_y = face_box.bottom + 12
        for i, text in enumerate(lines):
            screen.blit(font.render(text, True, (220, 220, 220)), (x0, details_y + i * 18))
        table_y = details_y + len(lines) * 18
        if cam["frame"] is not None:  # echtes Kamerabild statt Schema
            f = cam["frame"]
            img = pygame.image.frombuffer(f[..., ::-1].tobytes(), (f.shape[1], f.shape[0]), "RGB")
            camera_box = pygame.Rect(x0, table_y, 300, 170)
            view = img.get_rect().fit(camera_box)
            screen.blit(pygame.transform.smoothscale(img, view.size), view)
            tools = ", ".join(robot.tools()) or "keine Werkzeuge"
            screen.blit(font.render(tools, True, (220, 220, 220)), (x0, camera_box.bottom + 4))
            log_y = camera_box.bottom + 28
        else:
            table = pygame.Rect(x0, table_y, 300, 150)
            pygame.draw.rect(screen, (60, 50, 40), table)
            log_y = table.bottom + 12
            pygame.draw.circle(screen, (150, 150, 150), (x0 + 10, table.centery), 8)  # Arm-Basis
            for i, (name, (tx, ty)) in enumerate(robot.tools().items()):
                p = (x0 + 10 + int(tx * 600), table.centery - int(ty * 600))
                pygame.draw.circle(screen, (200, 120, 60), p, 6)
                screen.blit(font.render(f"{TOOLS.index(name) + 1}", True, (255, 255, 255)), (p[0] + 8, p[1] - 8))
        log_rows = (room_h - log_y) // 18
        for i, text in enumerate(log[-log_rows:]):
            screen.blit(font.render(text[:38], True, (180, 200, 180)), (x0, log_y + i * 18))
        screen.blit(font.render(KEYS, True, (150, 150, 150)), (8, room_h + 8))
        pygame.display.flip()


def watch_table(robot, cam):
    """Echte Tischkamera -> robot.on_table. Ohne Kalibrierung: Bildposition grob auf den Tisch abbilden."""
    import vision
    v, grab = vision.Vision(("table",)), vision.open_source(sys.argv)
    while True:
        frame = grab()
        dets = [d for d in v.detect(frame) if d["name"] in TOOLS]
        if v.H is not None:
            robot.on_table = v.tools(dets)
        else:  # ponytail: Platzhalter-Abbildung, bis calib.json existiert
            h, w = frame.shape[:2]
            robot.on_table = {d["name"]: (0.12 + 0.23 * (1 - d["center"][1] / h), 0.15 - 0.3 * d["center"][0] / w)
                              for d in dets}
        vision.draw(frame, dets, v)
        cam["frame"] = frame


if __name__ == "__main__":
    main()
