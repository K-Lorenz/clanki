"""2D-Simulation: `uv run sim.py` (nur Tastatur), `--voice` (Sprache), `--cam SRC` (echte Tischkamera).

Mit --cam kommen die Werkzeuge auf dem Tisch aus der echten Erkennung statt aus Fantasiewerten.

Maus links ziehen = Person bewegen, rechts klicken = Hindernis setzen/entfernen.
"""
import math
import os
import sys
import threading
import textwrap

import pygame

from brain import Brain
from emote_audio import EmoteAudio
from face_display import FacePlayer
from robot import TOOLS, FakeRobot

S = 100  # Pixel pro Meter
KEYS = (
    "Folgen: A alle  F Kappe  G rote Haare  M Merkmal  C komm her",
    "1-6 holen  Shift+1-6 Werkzeug drehen (über 45° schräg greift er nicht)  H loslassen  R Tisch neu",
    "Pfeile fahren/drehen  L Licht  B Fistbump  S Stopp  Leertaste reden",
)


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
    if "--voice" in sys.argv and os.environ.get("CLANKI_VOICE", "1") != "0":
        from voice import Voice
        voice = Voice(brain, audio=audio if audio.available else None,
                      log=lambda t: (print(t), log.append(t)))
        voice.start()

    cam = {}
    frame = None
    if "--cam" in sys.argv or "--image" in sys.argv:
        robot.observe_table({})
        threading.Thread(target=watch_table, args=(cam,), daemon=True).start()

    pygame.display.init()
    pygame.font.init()
    room_w, room_h = int(robot.ROOM[0] * S), int(robot.ROOM[1] * S)
    screen = pygame.display.set_mode((room_w + 320, room_h + 64))
    pygame.display.set_caption("Clanki Sim")
    face = FacePlayer()
    face_box = pygame.Rect(room_w + 10, 10, 300, 180)
    refresh = True
    font = pygame.font.SysFont("monospace", 14)
    clock = pygame.time.Clock()
    to_px = lambda x, y: (int(x * S), int(room_h - y * S))
    to_m = lambda px, py: (px / S, (room_h - py) / S)

    while True:
        dt = clock.tick(30) / 1000
        snapshot = cam.pop("latest", None)
        if snapshot is not None:
            frame, centers = snapshot
            robot.observe_table(centers)
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                return
            if e.type == pygame.WINDOWEXPOSED:
                refresh = True
            if e.type == pygame.MOUSEBUTTONDOWN and e.button == 3 and e.pos[0] < room_w:
                mx, my = to_m(*e.pos)
                near = [o for o in robot.obstacles if math.hypot(o[0] - mx, o[1] - my) < o[2]]
                if near:
                    robot.obstacles.remove(near[0])
                else:
                    robot.obstacles.append((mx, my, 0.3))
            if e.type == pygame.KEYDOWN:
                k = e.unicode.lower()
                if e.mod & pygame.KMOD_SHIFT and pygame.K_1 <= e.key <= pygame.K_6:
                    if brain.state == "IDLE":
                        robot.rotate_tool(TOOLS[e.key - pygame.K_1], math.radians(30))
                elif k and k in "123456":
                    say(brain.bring(TOOLS[int(k) - 1]))
                elif k == "c":
                    say(brain.come())
                elif k == "a":
                    say(brain.follow("person"))
                elif k == "f":
                    say(brain.follow("white_cap"))
                elif k == "g":
                    say(brain.follow("red_hair"))
                elif k == "m":
                    robot.person_appearance = "red_hair" if robot.person_appearance == "white_cap" else "white_cap"
                elif k == "h":
                    brain.release()
                elif k == "s":
                    say(brain.stop())
                elif k == "r" and not robot.camera_table and brain.state == "IDLE" and not robot.busy():
                    robot.reset_tools()
                elif e.key in (pygame.K_LEFT, pygame.K_RIGHT):
                    say(brain.turn("left" if e.key == pygame.K_LEFT else "right"))
                elif e.key in (pygame.K_UP, pygame.K_DOWN):
                    say(brain.move("forward" if e.key == pygame.K_UP else "backward"))
                elif k == "l":
                    say(brain.set_arm_light(not robot.arm_light_state()["enabled"]))
                elif k == "b":
                    say(brain.fistbump())
                elif k == " " and voice:
                    voice.wake()
        if pygame.mouse.get_pressed()[0] and pygame.mouse.get_pos()[0] < room_w:
            robot.person_pos = list(to_m(*pygame.mouse.get_pos()))

        brain.tick(dt)
        robot.step(dt)

        # --- Raum ---
        if refresh:
            screen.fill((24, 24, 28))
        # Den Gesichtsausschnitt bei unverändertem Animationsbild stehen lassen.
        screen.fill((24, 24, 28), (room_w, face_box.bottom, 320, room_h - face_box.bottom))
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
        head_color = (225, 225, 225) if robot.person_appearance == "white_cap" else (196, 74, 40)
        pygame.draw.circle(screen, head_color, to_px(*robot.person_pos), 25)
        seen = robot.person() is not None
        pygame.draw.circle(screen, (80, 160, 230), to_px(robot.x, robot.y), int(robot.RADIUS * S))
        pygame.draw.line(screen, (255, 255, 255), to_px(robot.x, robot.y),
                         to_px(robot.x + 0.4 * math.cos(robot.th), robot.y + 0.4 * math.sin(robot.th)), 3)

        # --- Seitenleiste ---
        clip = brain.face
        audio.face(clip)
        face.draw(screen, clip, face_box, force=refresh)
        refresh = False
        x0 = face_box.x
        lines = [f"{brain.state} · Person: {'ja' if seen else 'nein'}",
                 f"Arm: {robot.arm} {robot.holding or ''}",
                 f"v={robot.v:.2f} m/s  w={robot.w:.2f}", "Tisch (Draufsicht):"]
        details_y = face_box.bottom + 12
        for i, text in enumerate(lines):
            screen.blit(font.render(text, True, (220, 220, 220)), (x0, details_y + i * 18))
        table_y = details_y + len(lines) * 18
        if frame is not None:  # echtes Kamerabild statt Schema
            f = frame
            img = pygame.image.frombuffer(f[..., ::-1].tobytes(), (f.shape[1], f.shape[0]), "RGB")
            camera_box = pygame.Rect(x0, table_y, 300, 170)
            view = img.get_rect().fit(camera_box)
            screen.blit(pygame.transform.smoothscale(img, view.size), view)
            tools = ", ".join(robot.tools()) or "keine Werkzeuge"
            screen.blit(font.render(tools, True, (220, 220, 220)), (x0, camera_box.bottom + 4))
            log_y = camera_box.bottom + 28
        else:
            table = pygame.Rect(x0, table_y, 300, 180)
            draw_table(screen, font, table, robot)
            log_y = table.bottom + 12
        log_rows = (room_h - log_y) // 18
        log_width = (screen.get_width() - x0 - 8) // font.size("0")[0]
        log_lines = [line for entry in log[-log_rows:] for line in textwrap.wrap(entry, log_width)]
        for i, text in enumerate(log_lines[-log_rows:]):
            screen.blit(font.render(text, True, (180, 200, 180)), (x0, log_y + i * 18))
        for i, line in enumerate(KEYS):
            screen.blit(font.render(line, True, (150, 150, 150)), (8, room_h + 6 + i * 18))
        pygame.display.flip()


def draw_table(screen, font, area, robot):
    """Tisch von oben, Arm-Basis unten Mitte, +x nach vorn, +y nach links. Grau = Armrichtung,
    rot = zu schräg zum Greifen."""
    pygame.draw.rect(screen, (60, 50, 40), area)
    scale = area.height / 0.40  # Pixel pro Meter
    origin = (area.centerx, area.bottom - 8)
    px = lambda x, y: (round(origin[0] - scale * y), round(origin[1] - scale * x))
    pygame.draw.circle(screen, (150, 150, 150), origin, 6)
    for tool, (x, y) in robot.tools().items():
        shape = robot._tool_shapes.get(tool) if not robot.camera_table else None
        if shape:
            angle, length, width = shape
            dx, dy = math.cos(angle) * length / 2, math.sin(angle) * length / 2
            color = (220, 80, 60) if robot.grasp_problem(tool) else (218, 147, 78)
            pygame.draw.line(screen, color, px(x - dx, y - dy), px(x + dx, y + dy), max(3, round(width * scale)))
        else:
            pygame.draw.circle(screen, (218, 147, 78), px(x, y), 5)
        pygame.draw.line(screen, (120, 120, 120), origin, px(x, y), 1)
        tx, ty = px(x, y)
        screen.blit(font.render(str(TOOLS.index(tool) + 1), True, (255, 255, 255)), (tx + 5, ty - 16))


def watch_table(cam):
    """Neuesten Kamera-Snapshot bereitstellen. Die Simulation übernimmt ihn im Hauptthread."""
    import vision
    v, grab = vision.Vision(("table",)), vision.open_source(sys.argv)
    while True:
        frame = grab()
        dets = [d for d in v.detect(frame) if d["name"] in TOOLS]
        if v.H is not None:
            centers = v.tools(dets)
        else:  # ponytail: Platzhalter-Abbildung, bis calib.json existiert
            h, w = frame.shape[:2]
            centers = {d["name"]: (0.12 + 0.23 * (1 - d["center"][1] / h), 0.15 - 0.3 * d["center"][0] / w)
                       for d in dets}
        vision.draw(frame, dets, v)
        cam["latest"] = frame, centers


if __name__ == "__main__":
    main()
