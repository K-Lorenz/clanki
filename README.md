# Clanki

Fahrender Werkstatt-Companion, gebaut in einem 47-h-Robotik-Hackathon: *„Hey Clanki, bring mir die Ratsche“* → Clanki greift das Werkzeug vom Tisch, fährt zu dir, hebt den Tisch und reicht es dir.

Sprache → Ablaufsteuerung → Roboter. Bis die Hardware da ist, läuft alles gegen `FakeRobot` in einer 2D-Simulation.
Hardware: Raspberry Pi 5 + AI HAT+ (Hailo-8), 2 × 120°-Kamera, LiDAR, Waveshare RoArm-M2. Warum was so ist: [`docs/entscheidungen.md`](docs/entscheidungen.md).

## Loslegen

```
# uv installieren: https://docs.astral.sh/uv/  (Linux zusätzlich: portaudio für PyAudio)
uv run brain.py            # Selbsttest Ablaufsteuerung
uv run sim.py              # Simulation, Steuerung per Tastatur
```

| Datei | Inhalt |
|---|---|
| `robot.py` | `Robot`-Schnittstelle (Vertrag fürs Team) + `FakeRobot` |
| `brain.py` | Zustandsautomat; `uv run brain.py` = Selbsttest |
| `sim.py` | 2D-Fenster; `uv run sim.py` (Tastatur), `--voice`, `--cam SRC` (echte Tischerkennung) |
| `voice.py` | Wake-Word + ElevenLabs-Agent mit Client-Tools; `uv run voice.py` = Selbsttest ohne ElevenLabs |
| `setup_agent.py` | legt den ElevenLabs-Agenten per API an |
| `vision.py` | Person (YOLOE), Live-Ansicht, Tisch-Kalibrierung; `uv run vision.py test` |
| `table.py` | Werkzeuge: OpenCV trennt sie vom hellen Tisch, DINOv2 erkennt sie an angelernten Vorlagen |
| `lidar.py` | RPLIDAR C1 → Robot-Scan (72 Sektoren, 0 = vorn, links +); `uv run lidar.py` = Live-Abstände |
| `real_robot.py` | echter Roboter: LiDAR, Kameras; Fahrbasis/Tisch/Arm noch Platzhalter |
| `slam.py` | Selbstortung nur mit dem LiDAR: Rasterkarte + eigene Position; `uv run slam.py test` (simulierter Raum) |
| `base.py` | Fahrbasis: zwei STS3215-Bus-Servos als Antriebsräder (Radmodus, Notbremse ohne Befehl); `uv run base.py test` = Selbsttest |
| `roarm.py` | Waveshare RoArm-M2 per USB (JSON, Befehle aus dem Firmware-Quelltext); `uv run roarm.py` = Arm suchen + Position |
| `run.py` | Clanki auf dem Pi: `uv run run.py` (Tippbefehle) oder `--voice` |
| `face_display.py` | Clankis Gesichter ohne Hardware im Fenster oder Vollbild ansehen |

Wer Fahrbasis/Tisch/Arm baut, implementiert nur die Methoden aus `Robot` in `robot.py`.

## Clankis Gesicht

Die [Übersicht](faces/overview.png) und die [animierte Vorschau](faces/preview.gif) zeigen alle 24 Gesichter. Die Simulation zeigt das Gesicht neben dem Raum. Auf dem Pi folgt es der Ablaufsteuerung, der Fahrt per Browser und der Sprachsession.

```sh
uv run face_display.py --list                 # alle Gesichter und ihre IDs
uv run face_display.py --clip happy           # ein Gesicht mit Ton ausprobieren
uv run face_display.py --full                 # Vollbildvorschau ohne Roboter
uv run run.py --face --voice --http 8080       # Live-Gesicht auf dem Pi
```

In der Vorschau wechseln Pfeiltasten und Leertaste das Gesicht. Im Live-Betrieb weckt die Leertaste den Sprachmodus, wenn er aktiv ist. Escape schließt das Fenster. Für den Pi-Monitor wählt man `--face` (Gesicht) oder `--full` (Kamera und Radar). Die Bedienung per Browser (`--http`) lässt sich mit beiden kombinieren.

Im Leerlauf wird Clanki nach 45 Sekunden müde und schaut beim nächsten Wake-Word kurz überrascht. Die Animationen liegen als vorab gerenderte, indizierte PNG-Kacheln mit 320 × 192 Pixeln und 10 Bildern pro Sekunde vor. Der Player hält bis zu vier Bildbögen im Cache und zeichnet bei einem sichtbaren Bildwechsel neu. Die Bildbögen und Vorschaudateien lassen sich mit `python faces/render.py` und Pillow neu erzeugen.

Die [Hörprobe](sounds/preview.wav) enthält zwölf kurze Robotertöne. Die Gesichtsvorschau, die Simulation und Clanki spielen die Töne bei passenden Gesichtswechseln ab. Beim Aufwecken erklingt der Zuhörton oder nach dem Einschlafen der Überraschungston. Die Töne teilen sich mit ElevenLabs dieselbe PyAudio-Ausgabe und lassen vor und nach jedem Roboterton mindestens eine halbe Sekunde Pause. Wartende Gesichtstöne verfallen beim nächsten Gesichtswechsel. Mit `python sounds/render.py` lassen sich die WAV-Dateien neu erzeugen.

## ElevenLabs-Agent einrichten

Key holen (meldet dich im Browser an und schreibt ihn nach `.env`), dann Agent anlegen:

```
npx -y @elevenlabs/cli@latest onboard init   # API-Key -> .env
uv run setup_agent.py                         # legt den Agenten an, hängt ELEVENLABS_AGENT_ID an .env
uv run sim.py --voice
```

`voice.py` und `setup_agent.py` lesen `.env` selbst.
Prompt und Tools stehen in `setup_agent.py`.

Wake-Word „hey clanki“ (`models/hey_clanki.onnx`), Leertaste geht auch. Anderes Modell per `CLANKI_WAKEWORD=/pfad/modell.onnx`.

Linux braucht für PyAudio `portaudio` (Arch: `sudo pacman -S portaudio`).

## Auf dem Raspberry Pi 5 + AI HAT+

Raspberry Pi OS 64-bit (Trixie), `sudo apt install hailo-all portaudio19-dev pipewire-alsa` (ohne pipewire-alsa sieht PyAudio weder Mikro noch Bluetooth-Lautsprecher), dann:

```
git clone https://github.com/K-Lorenz/clanki && cd clanki
uv venv --python /usr/bin/python3 --system-site-packages   # Hailo + picamera2 kommen aus apt
UV_PYTHON=/usr/bin/python3 uv sync
```

Clanki komplett starten (Sprache, Stream unter `http://<pi>:8080`, Vollbild am Monitor):

```
CLANKI_TABLE_CAM=0 uv run run.py --voice --http 8080 --full
```

Autostart beim Hochfahren (startet nach Absturz neu): `deploy/install-autostart.sh`.
Anhalten, z. B. für Tests von Hand: `systemctl --user stop clanki`; mitlesen: `journalctl --user -u clanki -f`.
Geräte-Einstellungen (Kameras, Lautsprecher) in `~/.config/clanki.env`.

Im Stream: „Clanki ansprechen“ (statt Wake-Word), „Kalibrierung starten“ (Kamera gegen LiDAR), „Werkzeuge anlernen“.
Netzteil: offizielles 27-W-Pi-5-Netzteil oder Step-Down 5,1 V/≥5 A; Powerbanks/Hubs (5 V/3 A) führen unter Last zu Abstürzen.
PCIe auf Gen 2 lassen (`dtparam=pciex1_gen=2`), mit Gen 3 fiel der Hailo aus.

Die Personenerkennung nutzt dort automatisch den Hailo-8 (`yolov8s_h8.hef`, ~11 ms/Bild), die Werkzeugerkennung läuft auf der CPU (~1–2 s, nur auf Anfrage).

## Vision

```
uv run vision.py                     # Webcam 0
uv run vision.py --cam 2             # andere Kamera
uv run vision.py --cam pi0           # Pi-Kameramodul (pi0/pi1)
uv run vision.py --cam 'udp://0.0.0.0:5000?overrun_nonfatal=1&fifo_size=500000'   # Stream von woanders
uv run vision.py --image foto.jpg
uv run vision.py calib               # 4 Marken auf dem Tisch anklicken -> calib.json
```

Werkzeuge anlernen: Fotos mit `s` im Live-Fenster machen (Werkzeuge jedes Mal anders hinlegen), dann
`uv run vision.py teach snaps/*.jpg` und je Werkzeug hineinklicken (`c` = nicht im Bild). Vorlagen landen in
`models/tool-refs.npz` und werden ergänzt. Voraussetzung: heller, ruhiger Tisch, Werkzeuge berühren sich nicht
und liegen nicht am Bildrand. Knöpfe oben in `table.py` (`DARK_DIFF`, `SAT_MIN`, `MIN_SIM` …).
Kalibrierknöpfe Person: `PERSON_CONF`, `CAM_HFOV`, `PERSON_K`; Tisch: `TABLE_MARKS` (Lage der 4 Marken in Arm-Koordinaten, nachmessen!).

Webcam eines anderen Rechners übers Netz schicken (Empfänger: `--cam 'udp://[::]:5000?overrun_nonfatal=1&fifo_size=500000'`):

```
ffmpeg -f v4l2 -video_size 1280x720 -i /dev/video0 -c:v libx264 -preset ultrafast -tune zerolatency -g 15 -f mpegts udp://<ziel>:5000
```
