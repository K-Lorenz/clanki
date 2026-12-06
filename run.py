"""Clanki auf dem echten Roboter: Ablaufsteuerung + RealRobot (+ Sprache).

  uv run run.py            Befehle tippen, mit help anzeigen
  uv run run.py --sim      dieselben Befehle ohne Hardware ausprobieren
  uv run run.py --voice    Sprache (Wake-Word bzw. Enter = reden)
  --http [PORT]            Stream + Knöpfe im Browser (Standard 8080)
  --face                   Clankis Gesicht im Vollbild, Leertaste zum Reden, Escape zum Beenden
  --full                   Kamera und Radar im Vollbild
"""
import os
import sys
import threading
import time
from contextlib import ExitStack
from pathlib import Path

from alignment import DEFAULT_TOLERANCE_DEG
from brain import Brain
from emote_audio import EmoteAudio
from hotspot import HotspotMonitor
from real_robot import CHAT, RealRobot, compose, serve
from robot import TOOLS, FakeRobot
from runtime_settings import RuntimeSettings, settings_path

TICK = 0.05  # s; 20 Hz Regeltakt


COMMANDS = ("bring NAME [Grad] | check-tool NAME [Grad] | align-all [Grad] | come | "
            "follow [person|white_cap|red_hair] | folge mir | "
            "turn left|right [Grad] | move forward|backward [Meter] | light on|off | "
            "grip | open | fistbump | armstatus | release | stop | see | quit")


def command(brain, line):
    """Eine getippte Zeile an die Ablaufsteuerung; -> Antworttext."""
    parts = line.split()
    cmd, args = (parts[0], parts[1:]) if parts else ("", [])
    if cmd.casefold() == "folge" and [arg.casefold() for arg in args] == ["mir"]:
        return brain.follow()
    if cmd in ("bring", "check-tool"):
        if 1 <= len(args) <= 2:
            action = brain.bring if cmd == "bring" else brain.check_tool
            return action(*args)
        return f"Aufruf: {cmd} NAME [Grad]"
    if cmd == "align-all":
        if len(args) <= 1:
            return brain.align_all(*args)
        return "Aufruf: align-all [Grad]"
    if cmd == "light":
        if args not in (["on"], ["off"]):
            return "Aufruf: light on|off"
        return brain.set_arm_light(args == ["on"])
    if cmd == "turn":
        if 1 <= len(args) <= 2 and args[0] in ("left", "right"):
            return brain.turn(*args)
        return "Aufruf: turn left|right [Grad]"
    if cmd == "move":
        if 1 <= len(args) <= 2 and args[0] in ("forward", "backward"):
            return brain.move(*args)
        return "Aufruf: move forward|backward [Meter]"
    actions = {
        "come": brain.come,
        "follow": lambda: brain.follow(" ".join(args)) if args else brain.follow(),
        "release": lambda: brain.open_grip() if brain.state == "IDLE" and brain.robot.holding is None else brain.release(),
        "grip": brain.grip,
        "open": brain.open_grip,
        "fistbump": brain.fistbump,
        "armstatus": lambda: brain.operator_status,
        "stop": brain.stop,
        "see": brain.describe,
    }
    if cmd in actions:
        return actions[cmd]()
    return (f"Befehle: {COMMANDS}\n"
            f"Werkzeugtoleranz in Grad (0 bis 90, Standard {DEFAULT_TOLERANCE_DEG:g}). "
            f"Werkzeuge: {', '.join(TOOLS)}")


def main():
    simulation = "--sim" in sys.argv
    want_face = "--face" in sys.argv
    want_voice = "--voice" in sys.argv and os.environ.get("CLANKI_VOICE", "1") != "0"
    if want_face and "--full" in sys.argv:
        raise SystemExit("--face zeigt das Gesicht, --full die Kamera. Wähle eine Monitoransicht.")
    if simulation and ("--full" in sys.argv or "--http" in sys.argv):
        raise SystemExit("--sim startet die Konsole, sim.py die grafische Simulation.")
    with ExitStack() as stack:
        audio = EmoteAudio()
        if want_face or want_voice:
            stack.enter_context(audio)
        face = hotspot = screen = None
        if want_face:
            import pygame
            from face_display import FacePlayer, open_face_screen

            try:
                face = FacePlayer()
                screen = open_face_screen(face, full=True)
                if pygame.display.get_driver() == "offscreen":
                    raise pygame.error("Kein Monitor für SDL gefunden")
            except (OSError, pygame.error) as error:
                pygame.display.quit()
                print(f"Gesichtsanzeige nicht verfügbar: {error}", flush=True)
                face = None
            else:
                stack.callback(pygame.display.quit)
                if not simulation:
                    hotspot = stack.enter_context(HotspotMonitor())
                face.draw(screen, "idle", hotspot_connected=hotspot.connected if hotspot else None)
                pygame.display.flip()
        run(stack, simulation, want_voice, audio, face, screen, hotspot)


def under_clanki_service():
    try:
        groups = Path("/proc/self/cgroup").read_text(encoding="utf-8").splitlines()
    except OSError:
        return False
    return any(group.rsplit(":", 1)[-1].endswith("/clanki.service") for group in groups)


def run(stack, simulation, want_voice, audio, face, screen, hotspot):
    preferences = None if simulation else RuntimeSettings(settings_path())
    robot = FakeRobot() if simulation else RealRobot(preferences=preferences)
    if not simulation:
        stack.callback(robot.stop)
    stopping = threading.Event()
    voice = None

    def say(text):
        print(f"Clanki: {text}", flush=True)
        CHAT.append(f"Clanki: {text}")
        if voice:
            voice.report(text)

    def chat_log(text):  # Gesprächszeilen vom Voice-Agenten ("Du: …", "Clanki: …")
        print(text, flush=True)
        CHAT.append(text)

    brain = Brain(robot, say=say, preferences=preferences)
    if not simulation:
        robot.vision_brain = brain
    # CLANKI_VOICE=0 (z. B. in ~/.config/clanki.env): ohne ElevenLabs, Steuerung nur über Browser/Tastatur
    if want_voice:
        from voice import Voice
        voice = Voice(brain, audio=audio if audio.available else None, log=chat_log)
        voice.start()
    if "--http" in sys.argv:
        i = sys.argv.index("--http")
        port = int(sys.argv[i + 1]) if i + 1 < len(sys.argv) and sys.argv[i + 1].isdigit() else 8080
        serve(robot, port, wake=voice.wake if voice else None, stop=brain.stop,
              command=lambda line: command(brain, line),
              manual_drive=brain.drive_manually,
              brain=brain, restart=stopping.set if not simulation and under_clanki_service() else None)
    device = "Simulation" if simulation else f"LiDAR: Modell {robot.lidar.info['model']}, {robot.lidar.health}"
    print(f"{device}. Tippe 'help'.", flush=True)

    def read_input():
        for line in sys.stdin:
            if line.strip() == "quit":
                brain.stop()
                stopping.set()
                return
            if voice and not line.strip():
                voice.wake()
            else:
                print(command(brain, line), flush=True)
        # stdin zu (Hintergrundbetrieb ohne Tastatur): weiterlaufen, Bedienung über Sprache/Browser

    threading.Thread(target=read_input, daemon=True).start()
    # Ohne laufenden Desktop bricht Qt hart ab (nicht abfangbar): vorher nach dem X-Socket sehen
    display = os.environ.get("DISPLAY", "")
    full = "--full" in sys.argv and os.path.exists(f"/tmp/.X11-unix/X{display.lstrip(':').split('.')[0] or 0}")
    if "--full" in sys.argv and not full:
        print("Kein Bildschirm/Desktop gefunden, ohne Vollbild weiter.", flush=True)
    if full:
        import cv2
        try:
            cv2.namedWindow("Clanki", cv2.WINDOW_NORMAL)
            cv2.setWindowProperty("Clanki", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        except cv2.error as e:  # kein Monitor/Desktop: ohne Vollbild weiter, Stream und Sprache laufen trotzdem
            print(f"Kein Bildschirm, ohne Vollbild weiter: {e}", flush=True)
            full = False
    if face:
        import pygame
        from face_display import face_window_needs_redraw
    n = 0
    last_tick = time.monotonic()
    while not stopping.is_set():
        started = time.monotonic()
        dt = started - last_tick
        last_tick = started
        brain.tick(dt)
        if simulation:
            robot.step(dt)
        n += 1
        clip = brain.face
        audio.face(clip)
        if face:
            force = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    brain.stop()
                    return
                if face_window_needs_redraw(event.type, fullscreen=True):
                    force = True
                if event.type == pygame.KEYDOWN and event.key == pygame.K_SPACE and voice:
                    voice.wake()
            if face.draw(screen, clip, force=force, hotspot_connected=hotspot.connected if hotspot else None):
                pygame.display.flip()
        elif full and n % 4 == 0:  # Bildschirm mit 5 Hz reicht
            cv2.imshow("Clanki", compose(robot))
            cv2.waitKey(1)
        stopping.wait(max(0.0, TICK - (time.monotonic() - started)))


if __name__ == "__main__":
    main()
