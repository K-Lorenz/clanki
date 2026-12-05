"""Clanki auf dem echten Roboter: Ablaufsteuerung + RealRobot (+ Sprache).

  uv run run.py            Befehle tippen: bring <werkzeug> | come | table <höhe> | release | stop | see | quit
  uv run run.py --voice    Sprache (Wake-Word bzw. Enter = reden)
  --http [PORT]            Stream + Knöpfe im Browser (Standard 8080)
  --full                  Kamera und Radar im Vollbild am Pi-Monitor
  --face                  Clankis Gesicht im Vollbild (Leertaste: reden, Escape: beenden)
"""
import os
import sys
import threading
import time
from contextlib import nullcontext

from brain import Brain
from emote_audio import EmoteAudio
from real_robot import CHAT, RealRobot, compose, serve
from robot import TOOLS

TICK = 0.05  # s; 20 Hz Regeltakt


def command(brain, line):
    """Eine getippte Zeile an die Ablaufsteuerung; -> Antworttext."""
    cmd, _, arg = line.strip().partition(" ")
    actions = {
        "bring": lambda: brain.bring(arg),
        "come": brain.come,
        "table": lambda: brain.set_table(arg),
        "release": brain.release,
        "stop": brain.stop,
        "see": brain.describe,
    }
    if cmd in actions:
        return actions[cmd]()
    if cmd and cmd != "help":
        brain.show_confusion()
    return f"Befehle: {', '.join(actions)}, quit. Werkzeuge: {', '.join(TOOLS)}"


def main():
    if "--face" in sys.argv and "--full" in sys.argv:
        raise SystemExit("Für den Monitor entweder --face (Gesicht) oder --full (Diagnose) wählen.")
    # CLANKI_VOICE=0 (z. B. in ~/.config/clanki.env): ohne ElevenLabs, Steuerung nur über Browser/Tastatur
    voice_enabled = "--voice" in sys.argv and os.environ.get("CLANKI_VOICE", "1") != "0"
    audio = EmoteAudio()
    with audio if "--face" in sys.argv or voice_enabled else nullcontext():
        run(audio, voice_enabled)


def run(audio, voice_enabled):
    robot = RealRobot()
    voice = None

    def say(text):
        print(f"Clanki: {text}", flush=True)
        CHAT.append(f"Clanki: {text}")
        if voice:
            voice.report(text)

    def chat_log(text):  # Gesprächszeilen vom Voice-Agenten ("Du: …", "Clanki: …")
        print(text, flush=True)
        CHAT.append(text)

    brain = Brain(robot, say=say)
    if voice_enabled:
        from voice import Voice
        voice = Voice(brain, audio=audio, log=chat_log)
        voice.start()
    if "--http" in sys.argv:
        i = sys.argv.index("--http")
        port = int(sys.argv[i + 1]) if i + 1 < len(sys.argv) and sys.argv[i + 1].isdigit() else 8080
        serve(robot, port, wake=voice.wake if voice else None, stop=brain.stop,
              command=lambda line: command(brain, line),
              abort=lambda: brain.state != "IDLE" and brain.stop())  # nur einen laufenden Auftrag abbrechen
    print(f"LiDAR: Modell {robot.lidar.info['model']}, {robot.lidar.health}. Tippe 'help'.", flush=True)

    def read_input():
        for line in sys.stdin:
            if line.strip() == "quit":
                brain.stop()
                robot.stop()
                os._exit(0)  # aus dem Eingabe-Thread heraus den ganzen Prozess beenden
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
    face = None
    if "--face" in sys.argv:
        import pygame
        from face_display import FacePlayer, open_face_screen

        try:
            player = FacePlayer()
            screen = open_face_screen(player, full=True)
            if pygame.display.get_driver() == "offscreen":
                raise pygame.error("Kein Monitor für SDL gefunden")
            face = player
        except pygame.error as e:
            pygame.display.quit()
            print(f"Kein Bildschirm, ohne Gesicht weiter: {e}", flush=True)
    n = 0
    try:
        while True:
            started = time.monotonic()
            brain.tick(TICK)
            clip = brain.face
            audio.face(clip)
            n += 1
            if face:
                refresh = False
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        return
                    if event.type == pygame.WINDOWEXPOSED:
                        refresh = True
                    if event.type == pygame.KEYDOWN:
                        if event.key == pygame.K_ESCAPE:
                            return
                        if event.key == pygame.K_SPACE and voice:
                            voice.wake()
                if face.draw(screen, clip, force=refresh):
                    pygame.display.flip()
                time.sleep(max(0.0, TICK - (time.monotonic() - started)))
            elif full and n % 4 == 0:  # Bildschirm mit 5 Hz reicht
                cv2.imshow("Clanki", compose(robot))
                cv2.waitKey(1)
            else:
                time.sleep(TICK)
    finally:
        if face:
            try:
                robot.stop()
            finally:
                pygame.display.quit()


if __name__ == "__main__":
    main()
