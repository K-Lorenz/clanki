# Clanki

Fahrender Werkstatt-Companion, gebaut in einem 47-h-Robotik-Hackathon: *„Hey Clanki, bring mir die Ratsche“* → Clanki greift das Werkzeug vom Tisch, fährt zu dir und reicht es dir.

Sprache → Ablaufsteuerung → Roboter. Der Pi verwendet Fahrbasis, LiDAR, Kameras und RoArm. Dieselben Aufträge lassen sich mit `FakeRobot` simulieren.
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
| `setup_agent.py` | konfiguriert den ElevenLabs-Agenten und seine Werkzeuge |
| `vision.py` | Person (YOLOE), Live-Ansicht, Tisch-Kalibrierung; `uv run vision.py test` |
| `table.py` | Werkzeuge: OpenCV trennt sie vom hellen Tisch, DINOv2 erkennt sie an angelernten Vorlagen |
| `lidar.py` | RPLIDAR C1 → Robot-Scan (72 Sektoren, 0 = vorn, links +); `uv run lidar.py` = Live-Abstände |
| `real_robot.py` | echter Roboter: LiDAR, Kameras; Fahrbasis und RoArm mit Geräteerkennung |
| `slam.py` | Selbstortung nur mit dem LiDAR: Rasterkarte + eigene Position; `uv run slam.py test` (simulierter Raum) |
| `base.py` | Fahrbasis: zwei STS3215-Bus-Servos als Antriebsräder (Radmodus, Notbremse ohne Befehl); `uv run base.py test` = Selbsttest |
| `roarm.py` | Waveshare RoArm-M2 per USB (JSON, Befehle aus dem Firmware-Quelltext); `uv run roarm.py` = Arm suchen + Position |
| `run.py` | Clanki auf dem Pi: `uv run run.py` (Tippbefehle) oder `--voice` |

Wer Fahrbasis oder Arm anbindet, implementiert nur die Methoden aus `Robot` in `robot.py`.

## Werkzeuge vor dem Greifen ausrichten

Ein Werkzeug liegt greifbereit, wenn seine Längsachse radial zur Arm-Basis verläuft. Beide Enden dürfen zur Basis zeigen. Die Standardtoleranz beträgt **12°**. In der Befehlskonsole (`uv run run.py --sim`) lässt sie sich pro Auftrag zwischen 0° und 90° wählen.

| Befehl | Verhalten |
|---|---|
| `align-all 15` | Prüft die erkannten Werkzeuge und richtet jedes mit mehr als 15° Abweichung auf dem Tisch aus. |
| `check-tool ratchet 8` | Prüft nur die Ratsche, richtet sie bei Bedarf aus und lässt sie liegen. |
| `bring ratchet 8` | Führt dieselbe Prüfung aus und greift bei der Person am zuletzt erkannten Greifpunkt, sobald die Ratsche innerhalb von 8° liegt. |

Die [Animation](docs/tool-alignment.gif) zeigt eine um 90° verdrehte Ratsche. Im Modell stützt die rechte Backe ein Werkzeugende ab. Die linke Backe schwenkt auf einem Kreisbogen von links nach rechts. Nach jedem Stoß von höchstens 24° bestimmt Clanki die Lage neu. Wenn sich das Werkzeug kaum dreht oder die Kamera seine Längsachse nicht erkennt, bricht Clanki den Griff ab. Beim Sammelauftrag meldet er das betroffene Werkzeug und prüft das nächste. Die Tischkamera unterscheidet im vorhandenen Werkzeugsatz ein Exemplar pro Werkzeug-ID.

Im Fenster von `uv run sim.py` holt **4** die anfangs quer liegende Ratsche. **Umschalt+1** bis **Umschalt+6** verdrehen einzelne Werkzeuge um 30°. **A** richtet den Tisch mit der Standardtoleranz aus. Die Simulation nimmt freien Platz und einen festen Stützkontakt an. Auf dem Pi liefert die kalibrierte Tischkamera die gemessene Lage. Die Ausrichtbewegung am echten RoArm erfordert noch eine kalibrierte Ansteuerung.

## Direkte Sprachbefehle und Gesicht

Nach „Hey Clanki“ löst der Client eindeutige Anweisungen beim Eintreffen des ElevenLabs-Transkripts aus. „Stopp“ und „Halt“ brechen Fahrbefehle ab. „Links“ und „rechts“ drehen standardmäßig um 90°. „Dreh dich 45 Grad nach rechts“ gibt einen eigenen Winkel vor. „Vorwärts“ und „rückwärts“ fahren standardmäßig 25 cm; auch „Fahr 40 cm rückwärts“ ist möglich. Der zulässige Bereich reicht bis 360° bzw. 1 m je Auftrag. Die Basis schätzt die Bewegung aus Geschwindigkeit und Fahrzeit. Radschlupf beeinflusst die tatsächlich erreichte Strecke und den Winkel.

„Licht an“ schaltet die Armlampe und zeigt die leuchtende Glühbirne. „Licht aus“ schaltet die Lampe aus. „Gib mir einen Fistbump“ fordert das stationäre Angebot am Greifer an. Der Gesichtsausdruck begleitet den Versuch. Die Tischplatte ist fest.

Die 23 Gesichter liegen als vorgerenderte Bildbögen in `faces/`. Die Anzeige liest nur den gerade gewählten Clip und spielt ihn auf einer logischen Fläche von 320 × 192 Pixeln mit 10 Bildern pro Sekunde ab. Unveränderte Bilder überspringt sie. Bei Software-Skalierung verwendet sie einen begrenzten Bildpuffer (bis 16 MiB für den aktuellen Clip). Bei Hotspot-Ausfall erscheint das rote WLAN-Symbol in der oberen rechten Ecke.

## ElevenLabs-Agent einrichten

Key holen (meldet dich im Browser an und schreibt ihn nach `.env`), dann Agent anlegen:

```
npx -y @elevenlabs/cli@latest onboard init   # API-Key -> .env
uv run setup_agent.py                         # aktualisiert den konfigurierten Agenten oder legt einen neuen an
uv run sim.py --voice
```

`voice.py` und `setup_agent.py` lesen `.env` selbst.
Prompt und Tools stehen in `setup_agent.py`.

Wake-Word „hey clanki“ (`models/hey_clanki.onnx`), Leertaste geht auch. Anderes Modell per `CLANKI_WAKEWORD=/pfad/modell.onnx`.

Linux braucht für PyAudio `portaudio` (Arch: `sudo pacman -S portaudio`).

## Auf dem Raspberry Pi 5 + AI HAT+

Der Benutzerdienst erwartet diese Programmversion in `~/clanki`. Beim Aktualisieren die vorhandenen Gerätewerte in `~/.config/clanki.env`, die ElevenLabs-Konfiguration in `.env` und die Kalibrierdateien `calib.json` und `calib_front.json` übernehmen. Auf Raspberry Pi OS 64-bit (Trixie) installiert `sudo apt install hailo-all portaudio19-dev pipewire-alsa` die Systembibliotheken. Im Release-Verzeichnis:

```
cd ~/clanki
uv venv --python /usr/bin/python3 --system-site-packages   # Hailo + picamera2 kommen aus apt
UV_PYTHON=/usr/bin/python3 uv sync
```

Clanki komplett starten (Sprache, Stream unter `http://<pi>:8080`, Vollbild am Monitor):

```
CLANKI_TABLE_CAM=0 uv run run.py --voice --http 8080 --face
```

Für Sprachbetrieb muss `CLANKI_VOICE=1` in der Umgebung des Dienstes gelten (Standard). Der Dienst liest die Geräteeinstellungen aus `~/.config/clanki.env`. Die Variante `--full` zeigt die Kameradiagnose.

Beim Deployment mit `uv run setup_agent.py` die Sprachwerkzeuge des vorhandenen ElevenLabs-Agenten aktualisieren. `deploy/install-autostart.sh` installiert die mitgelieferte Unit. Einen bereits laufenden Dienst mit `systemctl --user restart clanki` auf die neue Version umstellen.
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
uv run vision.py calib               # 4 Marken aus Armsicht anklicken -> calib.json
```

Werkzeuge anlernen: Fotos mit `s` im Live-Fenster machen (Werkzeuge jedes Mal anders hinlegen), dann
`uv run vision.py teach snaps/*.jpg` und je Werkzeug hineinklicken (`c` = nicht im Bild). Vorlagen landen in
`models/tool-refs.npz` und werden ergänzt. Voraussetzung: heller, ruhiger Tisch, Werkzeuge berühren sich nicht
und liegen nicht am Bildrand. Knöpfe oben in `table.py` (`DARK_DIFF`, `SAT_MIN`, `MIN_SIM` …).
Kalibrierknöpfe Person: `PERSON_CONF`, `CAM_HFOV`, `PERSON_K`.

### Tischkamera und Greifer einmessen

Im Clanki-Webmenü **Einmessen & Feinjustierung** (`/armcal`) liegen Livebild und kartesische Draufsicht nebeneinander. Der Ursprung liegt an der Arm-Basis. **+X** zeigt nach vorn, **+Y** nach links. Alle Maße im Menü sind Millimeter.

1. Vom Arm aus in dieser Reihenfolge messen und im Bild anklicken: **rechts oben → links oben → links unten → rechts unten**. „Oben“ bezeichnet die vom Arm entfernte Tischkante. Die Armkoordinaten pro Ecke lassen sich eintippen oder direkt am geführten Arm übernehmen. Bei umgekehrtem Kamerablick die Ansicht horizontal oder vertikal spiegeln.
2. Die radiale Krümmung so justieren, dass die Gitterlinien an bekannten geraden Kanten auch *zwischen* den vier Marken stimmen. Mit einem zusätzlichen Prüfpunkt an einer bekannten Stelle die angezeigten X/Y-Werte vergleichen. Vier Eckpunkte allein bestimmen die Linsenkrümmung nicht.
3. Kamera-X/Y sowie Kamera- und Tischhöhe über demselben Boden eintragen, sobald sie gemessen sind. Leere X/Y-Felder verwenden zunächst die Mitte der eingemessenen Fläche. Die vier Marken reichen für Punkte auf dem Tisch. Für die Projektion oberhalb des Tisches braucht das Modell beide Höhen.
4. Versatz, Backenseite und Greifhöhe am Prüfpunkt einstellen. **Einmessung speichern** übernimmt das Kameramodell und die Mechanik gemeinsam. Der Greiftest im selben Menü verwendet die gespeicherten Werte und bewegt den Arm erst beim ausdrücklich ausgelösten Test.

Die Kameraansicht zeigt das Rohbild mit dem projizierten Modell. Die Werkzeugerkennung arbeitet mit dem entsprechend entzerrten Bild. Frühere `calib.json`-Dateien bleiben lesbar. In der automatischen Einmessung zeigt der Editor aus der Abbildung errechnete Referenzpunkte, bis vier echte Tischmarken gesetzt werden.

### Sperrvolumen und Greifer

Unter **Einmessen & Feinjustierung → Sperrzonen** eine Zone benennen und die äußersten Punkte im Arm-Koordinatensystem in mm erfassen. Zwei diagonal gegenüberliegende Ecken reichen aus. Aus den kleinsten und größten X-, Y- und Z-Werten aller Punkte entsteht ein achsenparalleler Quader. Draufsicht und Seitenansicht zeigen seine Ausdehnung.

- **Armposition hinzufügen** übernimmt die gemessene Position. Zum Führen den Arm festhalten und die Motoren lösen. Bei aktiven Zonen zum Wiederfestsetzen in die angezeigte Freigabeposition zurückführen.
- **Punkt langsam anfahren** fährt einen eingegebenen Punkt ausdrücklich über die gespeicherten Grenzen an. **Punkt neu messen** übernimmt anschließend die tatsächliche Position. **Sperrzonen und Greifer speichern** aktiviert den Entwurf dauerhaft in `calib.json`. Kameramarken und Kamerahöhe werden dafür nicht benötigt.
- **Greiferlänge, Außenbreite, Höhe und Abstand** bestimmen die Hülle zur Kollisionsprüfung. Die Maße müssen den montierten Greifer einschließlich überstehender Teile abdecken. **Öffnungsweite und zulässige Schräglage** bestimmen, welche Werkzeugquerschnitte die Greifprüfung akzeptiert.

Der RoArm-Treiber prüft bei aktiven Zonen vor dem Senden die aktuelle Rückmeldung und den gesamten geplanten XYZ-Weg. Er prüft die Hüllen von Sockel, Oberarm, Unterarm und Greifer einschließlich des Zusatzabstands. Berührung einer Zone sperrt den Befehl. Ungeprüfte Gelenkfahrten bleiben bei aktiver Zone gesperrt. Die Prüfung gilt für Clanki-Befehle am serienmäßigen M2 im Greifermodus. Handführung, Befehle anderer Steuerungen, mechanisches Nachschwingen und die tatsächliche Kontaktkraft liegen außerhalb des Modells. Die Werkbankprüfung am konkreten Aufbau steht aus.

Die Grenzen der Quader werden beim Laden oder Speichern einmal aus den Messpunkten ermittelt. Pro Fahrt deckt die Prüfung den Weg mit Abschnitten von höchstens 12 mm ab und vergleicht die zusammengefassten Gelenk- und Greiferhüllen mit den gespeicherten Quadern. Zusätzliche Lehrpunkte im selben Quader verursachen während der Fahrt keinen zusätzlichen Rechenaufwand. Für einen freien Weg von 119 mm dauerte die reine Geometrieprüfung auf einem AMD64-Entwicklungsrechner rund 0,13 ms bei einer Zone, 0,22 ms bei acht und 0,55 ms bei 32 Zonen (Python 3.12, Median aus sieben Reihen à 150 Aufrufen). Die USB-Rückmeldung kommt hinzu. Eine Zeitmessung auf dem Pi steht aus.

Unter **Fahren** schließt **Greifen** die Backen an Ort und Stelle. **Loslassen** öffnet einen manuell geschlossenen Greifer wieder. Für **Fistbump anbieten** den leeren Greifer zunächst mit freien Backen schließen und der Kamera die Hand zeigen. Bei der Meldung **Fistbump bereit** kann die Person den stillstehenden Greifer antippen. Stopp, Handverlust oder Zeitablauf beenden das Angebot. Die Simulation zeigt zusätzlich eine kurze Annäherung mit Abstand.

Die **Armlampe** lässt sich unter **Fahren**, in der Clanki-Konsole mit `light on` und `light off` oder per Sprache („Schalte die Armlampe ein“) bedienen. Das Sprachtool heißt `set_arm_light` und erwartet den booleschen Parameter `enabled`. Das Panel zeigt den letzten über USB gesendeten Schaltbefehl. Nach dem Start ist der Zustand unbekannt. Die LED am RoArm-M2-S wird mit dem Firmwarebefehl T114 geschaltet. [Waveshare-Dokumentation](https://www.waveshare.com/wiki/RoArm-M2-S_Python_Serial_Communication_Control)

Webcam eines anderen Rechners übers Netz schicken (Empfänger: `--cam 'udp://[::]:5000?overrun_nonfatal=1&fifo_size=500000'`):

```
ffmpeg -f v4l2 -video_size 1280x720 -i /dev/video0 -c:v libx264 -preset ultrafast -tune zerolatency -g 15 -f mpegts udp://<ziel>:5000
```
