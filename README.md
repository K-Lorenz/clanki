# Clanki

# This boi won us 2nd place at KIT:Ignite for a personal companion 06.12.26
# Team: Jonas, Konrad, Stephan

Fahrender Werkstatt-Companion, gebaut in einem 47-h-Robotik-Hackathon: *„Hey Clanki, bring mir die Ratsche“* → Clanki greift das Werkzeug vom Tisch, fährt zu dir und reicht es dir.

Sprache → Ablaufsteuerung → Roboter. Auf dem Raspberry Pi steuert Clanki Fahrbasis und Greifarm. Am PC führt `FakeRobot` dieselben Fahrbefehle in der 2D-Simulation aus.
Hardware: Raspberry Pi 5 + AI HAT+ (Hailo-8), 2 × 120°-Kamera, LiDAR, Waveshare RoArm-M2. Warum was so ist: [`docs/entscheidungen.md`](docs/entscheidungen.md).

Die [Werkstatt-Kurzanleitung](docs/werkstatt.md) beschreibt die USB-Steuerungen für Windows und enthält die Druckdateien für Räder und Hub.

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
| `vision.py` | Person (YOLOE), Live-Ansicht, Werkzeuge; `uv run vision.py test` |
| `greifen.py` | Einmessung Tischkamera → Arm, Greifziel mit Versatz, Schräglage; `uv run greifen.py` |
| `table.py` | Werkzeuge: OpenCV trennt sie vom hellen Tisch, DINOv2 erkennt sie an angelernten Vorlagen |
| `lidar.py` | RPLIDAR C1 → Robot-Scan (72 Sektoren, 0 = vorn, links +); `uv run lidar.py` = Live-Abstände |
| `real_robot.py` | echter Roboter: LiDAR, Kameras; Ansteuerung von Fahrbasis und Greifarm |
| `slam.py` | Selbstortung nur mit dem LiDAR: Rasterkarte + eigene Position; `uv run slam.py test` (simulierter Raum) |
| `base.py` | Fahrbasis: zwei STS3215-Bus-Servos als Antriebsräder (Radmodus, Notbremse ohne Befehl); `uv run base.py test` = Selbsttest |
| `roarm.py` | Waveshare RoArm-M2 per USB (JSON, Befehle aus dem Firmware-Quelltext); `uv run roarm.py` = Arm suchen + Position |
| `run.py` | Clanki auf dem Pi: `uv run run.py` (Tippbefehle) oder `--voice` |

Wer Fahrbasis oder Greifarm anbinden will, implementiert nur die Methoden aus `Robot` in `robot.py`.

## Greifen

Clanki greift ein Werkzeug an seinem Greifpunkt: der unter **Anlernen** angeklickten Stelle, sonst der dicksten Stelle nahe dem Schwerpunkt. Der Arm hat kein drehbares Handgelenk. Liegt das Werkzeug dort mehr als **45°** schräg zur Armrichtung oder ist es breiter als der Greifer (60 mm), bittet Clanki darum, es anders hinzulegen. Ob der Griff hält, erkennt er am Greiferwinkel: Geht der Greifer ganz zu, war es daneben. Dann fährt er hoch, erkennt das Werkzeug neu und greift erneut, höchstens dreimal.

Die Umrechnung vom Tischbild in Arm-Koordinaten kommt aus der Einmessung auf der Seite **Greifen** (`greifen.py`, siehe unten). Ohne Einmessung greift Clanki nicht.

Im Fenster von `uv run sim.py` holen **1** bis **6** ein Werkzeug. **Umschalt+1** bis **Umschalt+6** verdrehen es um 30°; rot gezeichnete Werkzeuge liegen zu schräg.

## Direkte Sprachbefehle und Gesicht

Clanki erkennt eindeutige Anweisungen im ElevenLabs-Transkript. „Links“ und „rechts“ drehen standardmäßig um 90°. „Vorwärts“ und „rückwärts“ fahren standardmäßig 25 cm. Winkel und Strecken werden aus der Fahrzeit geschätzt. „Stopp“ bricht den Auftrag ab. Clanki fährt nur, wenn der LiDAR den dafür nötigen Bereich als frei misst.

In der Simulation starten die Pfeiltasten Direktfahrten. **L** schaltet die Armlampe und **B** startet den Fistbump.

Die [Gesichtsübersicht](faces/overview.png) und die [animierte Vorschau](faces/preview.gif) zeigen alle 23 Emotes. Die [Hörprobe](sounds/preview.wav) enthält die zugehörigen Robotertöne. Die Live-Anzeige zeichnet nur sichtbare Bildänderungen. Bei fehlender Hotspot-Verbindung erscheint ein rotes WLAN-Symbol.

```sh
uv run face_display.py --list            # Namen der Emotes anzeigen
uv run face_display.py --clip turn_left  # Vorschau am PC
uv run face_display.py --full            # Vollbild
```

Links, rechts und die Leertaste wechseln das Gesicht in der Vorschau. Escape schließt sie. Mit Pillow erzeugt `python faces/render.py` die Bildbögen neu. `python sounds/render.py` erzeugt die WAV-Dateien.

## ElevenLabs-Agent einrichten

Der erste Befehl öffnet die Anmeldung im Browser und speichert den API-Key in `.env`.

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

Raspberry Pi OS 64-bit (Trixie), `sudo apt install hailo-all portaudio19-dev pipewire-alsa` (ohne pipewire-alsa sieht PyAudio weder Mikro noch Bluetooth-Lautsprecher), dann:

```
git clone https://github.com/K-Lorenz/clanki && cd clanki
uv venv --python /usr/bin/python3 --system-site-packages   # Hailo + picamera2 kommen aus apt
UV_PYTHON=/usr/bin/python3 uv sync
```

Clanki komplett starten (Sprache, Stream unter `http://<pi>:8080`, Vollbild am Monitor):

```
CLANKI_TABLE_CAM=0 uv run run.py --voice --http 8080 --face
```

Autostart beim Hochfahren (startet nach Absturz neu): `deploy/install-autostart.sh`.
Anhalten, z. B. für Tests von Hand: `systemctl --user stop clanki`; mitlesen: `journalctl --user -u clanki -f`.
Geräte-Einstellungen (Kameras, Lautsprecher) in `~/.config/clanki.env`. `CLANKI_WIFI_INTERFACE` wählt die WLAN-Schnittstelle (Standard `wlan0`). Mit `CLANKI_HOTSPOT_SSID` lässt sich die Anzeige auf einen bestimmten Hotspot einstellen.

Beim Update die Gerätewerte, `.env`, Kameraeinmessungen und Werkzeugvorlagen übernehmen. `uv run setup_agent.py` aktualisiert die Sprachwerkzeuge des vorhandenen ElevenLabs-Agenten.

Im Stream: „Clanki wecken“ (statt Wake-Word), „Vorderkamera kalibrieren“ (Kamera gegen LiDAR), „Karte neu“.
Netzteil: offizielles 27-W-Pi-5-Netzteil oder Step-Down 5,1 V/≥5 A; Powerbanks/Hubs (5 V/3 A) führen unter Last zu Abstürzen.
PCIe auf Gen 2 lassen (`dtparam=pciex1_gen=2`), mit Gen 3 fiel der Hailo aus.

Die Personenerkennung nutzt dort automatisch den Hailo-8 (`yolov8s_h8.hef`, ~11 ms/Bild), die Werkzeugerkennung läuft auf der CPU (~1–2 s, nur auf Anfrage).

### Zielperson wählen und fahren

Nach dem Einschalten wartet Clanki auf einen Auftrag. Auf der Seite „Steuern“ (`http://<pi>:8080/drive`) wählt **Folge weißer Kappe / roten Haaren / jeder Person** die **Zielperson**. „Weiße Kappe“ ist voreingestellt. **Komm her** fährt einmal zur erfassten Position der Zielperson. **Folgen** fährt ihr fortlaufend nach. Auch „Bring mir …“ verwendet die gewählte Zielperson. Die Auswahl gilt für Browser, Tippbefehle und Sprache.

Die Fahreinstellungen stehen in `runtime_settings.py` und in der gespeicherten Einstellungsdatei (im Browser nicht mehr einstellbar): **Tempo** (0,05–0,30 m/s, anfangs 0,15 m/s) und **maximaler Suchwinkel** (0–180°, anfangs 180°) gelten für alle Zielauswahlen, auch bei „Komm her“ und „Bring mir …“. Das Steuerkreuz nutzt dasselbe Tempo. **Stoppabstand** (0,6–3,0 m, anfangs 1,5 m) und **Abstandstoleranz** (±5 bis ±50 cm, anfangs ±20 cm) gelten für „Folgen“ und „Komm her“. Für die Werkzeugübergabe beträgt der Ankunftsabstand 0,75 m. 

Die **Toleranz um die Bildmitte** bestimmt die Breite des Streifens zwischen den beiden Linien im Frontbild (5–60 % der Bildbreite). Bei den voreingestellten 20 % reichen die Linien von 40 bis 60 % der Bildbreite. Beim Folgen dreht sich Clanki auf der Stelle zur Person, bis ihr Kopf zwischen den Linien liegt. Auch im richtigen Abstand kann er sich so neu ausrichten. Kommt die Person zu nah, hat das gerade Zurücksetzen Vorrang. Clanki nutzt dafür höchstens das halbe eingestellte Tempo. Ein Hindernis oder fehlende aktuelle LiDAR-Messungen im Rückraum begrenzen die Rückfahrt.

Mit den Startwerten stehen beide Räder still, sobald die Person zwischen 1,30 und 1,70 m entfernt und zwischen den Linien sichtbar ist. **Folgen** bleibt aktiv und reagiert, wenn die Person einen der Bereiche verlässt. **Komm her** plant den Weg zur ersten bestätigten Position und endet beim ersten gemeinsamen Halt. Für die Ankunft zählt die aktuelle Sichtung der zugeordneten Person. Ein Halt wegen eines Hindernisses oder Sichtverlusts löst keine Ankunftsmeldung aus.

Die **Erkennungsrate** legt fest, wie viele neue Bilder der Frontkamera Clanki pro Sekunde höchstens auswertet. Der Regler reicht von 2 bis 8 Bildern/s und startet bei 3. Er gilt für alle Zielpersonen und Aufträge. Bei 2 Bildern/s liegen mindestens 0,5 Sekunden zwischen zwei Auswertungen. Das spart Rechenarbeit, schnell bewegte Personen können sich zwischen den Bildern aber weiter bewegen. LiDAR und Fahrsteuerung behalten ihren eigenen Takt.

| Tippbefehl | Sprachbefehl |
|---|---|
| `come` | „Komm her.“ |
| `follow` oder `folge mir` | „Folge mir.“ (gewählte Zielperson) |
| `follow person` | „Folge einer Person ohne bestimmtes Merkmal.“ |
| `follow white_cap` | „Folge der Person mit der weißen Kappe.“ |
| `follow red_hair` | „Folge der Person mit roten Haaren.“ |
| `stop` | „Stopp!“ |

Nach Übernahme der Änderungen den laufenden Pi-Dienst mit `systemctl --user restart clanki` neu starten. Wer Sprache nutzt, führt vorher einmal `uv run setup_agent.py` aus, damit der ElevenLabs-Agent den neuen Auftrag kennt.

Für den ersten Fahrtest den Arm in Ruhepose bringen und in einer freien Fläche vor die Vorderkamera treten. „Folgen“ wählen und einen Schritt zur Seite gehen. Sobald der Kopf eine Linie im Frontbild überschreitet, soll sich Clanki bei freiem Platz zur Person drehen. Anschließend zurücktreten und beobachten, wie er wieder nachfährt. Bei „Komm her“ endet der Auftrag, sobald Abstand und Bildausrichtung erstmals passen.

Zum Testen der Suche mit der Kappe links oder rechts aus dem Bild gehen. Clanki hält drei Sekunden an und dreht sich dann auf der Stelle zur zuletzt gesehenen Seite. Der eingestellte Suchwinkel begrenzt die Drehung. Bei 0° bleibt Clanki stehen. Sobald er die Person wieder zuordnen kann, folgt er ihr weiter. Bei mehreren möglichen Zielen, fehlenden aktuellen Kamerabildern oder ungenügendem Platz laut LiDAR bleibt er stehen. Ein veralteter LiDAR-Scan sperrt die Bewegung ebenfalls. „Stopp“ beendet das Folgen auch während der Suche.

„Folgen“, „Komm her“ und „Bring mir …“ beginnen die Suche ohne erste Sichtung nach drei Sekunden mit einer Linksdrehung auf der Stelle. Die Steuerung schätzt den Suchwinkel aus Drehbefehl und Zeit. Ist er ausgeschöpft, wartet Clanki im Stand auf die erste eindeutige Sichtung. Verliert er die bereits zugeordnete Person bei der Anfahrt mit „Komm her“ oder „Bring mir …“, sucht er zur zuletzt gesehenen Seite. Bei unklarer Zuordnung, ausgeschöpftem Suchwinkel oder nach 15 Sekunden ohne bestätigte Sichtung bricht er den Auftrag ab. Die Kamera gleicht Position und Farbe der Oberbekleidung ab. Bei ähnlich gekleideten Personen an derselben Stelle kann die Zuordnung irren.

Bei **„Bring mir …“** folgt Clanki der ausgewählten Person bis in Übergabereichweite (höchstens 0,75 m). Er beginnt erst zu greifen, wenn die Basis steht und die Person innerhalb der eingestellten Mittentoleranz zu sehen ist. Beim Greifen und Reichen bleiben die Räder stehen. Entfernt sich die Person, während Clanki das Werkzeug hält, bleibt der Greifer geschlossen. Kommt sie wieder in Reichweite und in die Bildmitte, bietet er es ihr erneut an. Dafür braucht er ein neues „Danke“ oder „Lass los“. Nach 15 Sekunden ohne Sichtung oder bei unklarer Zuordnung endet der Auftrag.

Nach bestätigtem Loslassen wartet Clanki auf die Rückmeldung, dass der Greifer offen und der Arm in Ruhepose ist. Dann folgt er derselben Person ohne Werkzeug mit dem eingestellten Stoppabstand weiter. „Stopp“ beendet den Auftrag jederzeit.

Clanki vergleicht die Helligkeit der Kappe mit ihrer Umgebung. Ist die Kappe kurz im Schatten, reicht nach einem klaren Treffer auch ein schwächerer Hinweis am Kopf derselben Person. Dafür muss die Kamera den Körper weiterhin eindeutig im aktuellen Bild erkennen. Ähnlich gefärbte Kopfbedeckungen können ebenfalls passen. Ein neuer Follow-Befehl startet eine neue Zielauswahl. Der automatische Übergang von der Werkzeugübergabe zum Folgen behält die Zuordnung bei.

In der Simulation (`uv run sim.py`) startet **A** das Folgen einer Person mit beliebigem Kopfmerkmal, **F** wählt die weiße Kappe und **G** rote Haare. **C** fährt einmal zur erfassten Position der ausgewählten Person. Mit **M** wechselt die sichtbare Person das Merkmal. Die Person lässt sich mit gedrückter linker Maustaste bewegen, **S** stoppt den Versuch.

Ohne Hardware prüfen `uv run python -m unittest discover -s tests` die Erkennung und die Befehle. `uv run brain.py` simuliert das Anfahren, Abstandhalten und Anhalten.

## Vision

```
uv run vision.py                     # Webcam 0
uv run vision.py --cam 2             # andere Kamera
uv run vision.py --cam pi0           # Pi-Kameramodul (pi0/pi1)
uv run vision.py --cam 'udp://0.0.0.0:5000?overrun_nonfatal=1&fifo_size=500000'   # Stream von woanders
uv run vision.py --image foto.jpg
```

Werkzeuge anlernen: Fotos mit `s` im Live-Fenster machen (Werkzeuge jedes Mal anders hinlegen), dann
`uv run vision.py teach snaps/*.jpg` und je Werkzeug hineinklicken (`c` = nicht im Bild). Vorlagen landen in
`models/tool-refs.npz` und werden ergänzt. Voraussetzung: heller, ruhiger Tisch, Werkzeuge berühren sich nicht
und liegen nicht am Bildrand. Knöpfe oben in `table.py` (`DARK_DIFF`, `SAT_MIN`, `MIN_SIM` …).
Kalibrierknöpfe Person: `PERSON_CONF`, `CAM_HFOV`, `PERSON_K`.

### Greifen einmessen (Seite „Greifen“)

Alles auf `http://<pi>:8080/greifen`. Das Livebild zeigt Einmesspunkte (grün gut, rot neu messen), den gesetzten Bildpunkt (gelbes Kreuz), erkannte Werkzeuge und Clankis Greifpunkt (lila). Bei gelösten Motoren zeigt ein türkises Kreuz, wo der Greifer laut Arm steht.

1. **Punkte:** Eine Marke (Münze, Klebepunkt) auf den Tisch legen und im Bild anklicken. Arm festhalten, **Arm locker**, die Greifermitte (zwischen den Backen) genau auf die Marke setzen, **Punkt übernehmen**. 5–6 Punkte über den ganzen Tisch verteilt. Ab vier Punkten rechnet Clanki eine Homographie (Pixel → Arm-x/y) und eine Tischebene (z) und zeigt je Punkt den Restfehler. Punkte über 5 mm sind rot: **Letzten Punkt löschen** und neu messen.
2. **Drei geführte Griffe:** Werkzeug wählen, **zeigen**. Arm festhalten, **Arm locker**, den Greifer so hinführen, wie er das Werkzeug dort greifen soll, **Greifen**. Dreimal, das Werkzeug jedes Mal woanders hinlegen. Aus der Abweichung zu Clankis Greifpunkt entstehen drei Werte: quer und entlang der Armrichtung und die Greifhöhe über dem Tisch (Mittelwert). Eine Streuung über 5 mm spricht für schlechte Punkte.
3. **Greiftest:** Werkzeug wählen, **Greiftest**. Clanki greift mit der Einmessung, hebt an und legt wieder ab.

Gespeichert wird unter `"greifen"` in `calib.json` (`{"punkte": [[u, v, x, y, z], …], "versatz": [quer, entlang, höhe]}`). Der Greifer fährt nie tiefer als 3 mm über die tiefste eingemessene Tischstelle. `uv run greifen.py` prüft die Rechnung ohne Hardware.

### Steuern

Die Seite **Steuern** hat das Steuerkreuz (gedrückt halten, auch Pfeiltasten), Auftragsknöpfe für alle Werkzeuge, Komm her, Folgen (auch mit Zielperson), Loslassen, Greifer auf, Fistbump und die Armlampe. **Greifer auf** öffnet den Greifer auch, wenn der Arm nach einem Fehler gesperrt ist.

Für **Fistbump anbieten** den leeren Greifer zunächst mit freien Backen schließen und der Kamera die Hand zeigen. Bei der Meldung **Fistbump bereit** kann die Person den stillstehenden Greifer antippen. Stopp, Handverlust oder Zeitablauf beenden das Angebot. Die Simulation zeigt zusätzlich eine kurze Annäherung mit Abstand.

Die **Armlampe** lässt sich unter **Steuern**, in der Konsole mit `light on` und `light off` oder per Sprache schalten.

Webcam eines anderen Rechners übers Netz schicken (Empfänger: `--cam 'udp://[::]:5000?overrun_nonfatal=1&fifo_size=500000'`):

```
ffmpeg -f v4l2 -video_size 1280x720 -i /dev/video0 -c:v libx264 -preset ultrafast -tune zerolatency -g 15 -f mpegts udp://<ziel>:5000
```
