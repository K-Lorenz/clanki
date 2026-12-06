# Clanki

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
| `vision.py` | Person (YOLOE), Live-Ansicht, Tisch-Kalibrierung; `uv run vision.py test` |
| `table.py` | Werkzeuge: OpenCV trennt sie vom hellen Tisch, DINOv2 erkennt sie an angelernten Vorlagen |
| `lidar.py` | RPLIDAR C1 → Robot-Scan (72 Sektoren, 0 = vorn, links +); `uv run lidar.py` = Live-Abstände |
| `real_robot.py` | echter Roboter: LiDAR, Kameras; Ansteuerung von Fahrbasis und Greifarm |
| `slam.py` | Selbstortung nur mit dem LiDAR: Rasterkarte + eigene Position; `uv run slam.py test` (simulierter Raum) |
| `base.py` | Fahrbasis: zwei STS3215-Bus-Servos als Antriebsräder (Radmodus, Notbremse ohne Befehl); `uv run base.py test` = Selbsttest |
| `roarm.py` | Waveshare RoArm-M2 per USB (JSON, Befehle aus dem Firmware-Quelltext); `uv run roarm.py` = Arm suchen + Position |
| `run.py` | Clanki auf dem Pi: `uv run run.py` (Tippbefehle) oder `--voice` |

Wer Fahrbasis oder Greifarm anbinden will, implementiert nur die Methoden aus `Robot` in `robot.py`.

## Werkzeuge vor dem Greifen ausrichten

Ein Werkzeug liegt greifbereit, wenn seine Längsachse radial zur Arm-Basis verläuft. Beide Enden dürfen zur Basis zeigen. Die Standardtoleranz beträgt **12°**. In der Befehlskonsole (`uv run run.py --sim`) lässt sie sich pro Auftrag zwischen 0° und 90° wählen.

| Befehl | Verhalten |
|---|---|
| `align-all 15` | Prüft die erkannten Werkzeuge und richtet jedes mit mehr als 15° Abweichung auf dem Tisch aus. |
| `check-tool ratchet 8` | Prüft nur die Ratsche, richtet sie bei Bedarf aus und lässt sie liegen. |
| `bring ratchet 8` | Führt dieselbe Prüfung aus und greift bei der Person am zuletzt erkannten Greifpunkt, sobald die Ratsche innerhalb von 8° liegt. |

Die [Animation](docs/tool-alignment.gif) zeigt eine um 90° verdrehte Ratsche. Im Modell stützt die rechte Backe ein Werkzeugende ab. Die linke Backe schwenkt auf einem Kreisbogen von links nach rechts. Nach jedem Stoß von höchstens 24° bestimmt Clanki die Lage neu. Wenn sich das Werkzeug kaum dreht oder die Kamera seine Längsachse nicht erkennt, bricht Clanki den Griff ab. Beim Sammelauftrag meldet er das betroffene Werkzeug und prüft das nächste. Die Tischkamera unterscheidet im vorhandenen Werkzeugsatz ein Exemplar pro Werkzeug-ID.

Im Fenster von `uv run sim.py` holt **4** die anfangs quer liegende Ratsche. **Umschalt+1** bis **Umschalt+6** verdrehen einzelne Werkzeuge um 30°. **Umschalt+A** richtet die Werkzeuge mit der Standardtoleranz aus. Die Simulation nimmt freien Platz und einen festen Stützkontakt an. Auf dem Pi liefert die kalibrierte Tischkamera die gemessene Lage. Die Ausrichtbewegung am echten RoArm erfordert noch eine kalibrierte Ansteuerung.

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

Im Stream: „Clanki ansprechen“ (statt Wake-Word), „Kalibrierung starten“ (Kamera gegen LiDAR), „Werkzeuge anlernen“.
Netzteil: offizielles 27-W-Pi-5-Netzteil oder Step-Down 5,1 V/≥5 A; Powerbanks/Hubs (5 V/3 A) führen unter Last zu Abstürzen.
PCIe auf Gen 2 lassen (`dtparam=pciex1_gen=2`), mit Gen 3 fiel der Hailo aus.

Die Personenerkennung nutzt dort automatisch den Hailo-8 (`yolov8s_h8.hef`, ~11 ms/Bild), die Werkzeugerkennung läuft auf der CPU (~1–2 s, nur auf Anfrage).

### Zielperson wählen und fahren

Nach dem Einschalten wartet Clanki auf einen Auftrag. Auf der Seite „Steuern“ (`http://<pi>:8080/drive`) zuerst die **Zielperson** wählen. „Weiße Kappe“ ist voreingestellt. „Alle Personen“ erlaubt die Auswahl einer Person unabhängig vom Kopfmerkmal, „Rote Haare (Test)“ sucht nach roten Haaren. **Komm her** fährt einmal zur erfassten Position der Zielperson. **Folgen** fährt ihr fortlaufend nach. Auch „Bring mir …“ verwendet die gewählte Zielperson. Die Auswahl gilt für Browser, Tippbefehle und Sprache.

Auf der Fahrseite gelten **Tempo** (0,05–0,30 m/s, anfangs 0,15 m/s) und **maximaler Suchwinkel** (0–180°, anfangs 180°) für alle Zielauswahlen, auch bei „Komm her“ und „Bring mir …“. Das Steuerkreuz nutzt dasselbe Tempo. **Stoppabstand** (0,6–3,0 m, anfangs 1,5 m) und **Abstandstoleranz** (±5 bis ±50 cm, anfangs ±20 cm) gelten für „Folgen“ und „Komm her“. Für die Werkzeugübergabe beträgt der Ankunftsabstand 0,75 m. Änderungen an den Reglern gelten im laufenden Betrieb.

Die **Toleranz um die Bildmitte** bestimmt die Breite des Streifens zwischen den beiden Linien im Frontbild (5–60 % der Bildbreite). Bei den voreingestellten 20 % reichen die Linien von 40 bis 60 % der Bildbreite. Beim Folgen dreht sich Clanki auf der Stelle zur Person, bis ihr Kopf zwischen den Linien liegt. Auch im richtigen Abstand kann er sich so neu ausrichten. Kommt die Person zu nah, hat das gerade Zurücksetzen Vorrang. Clanki nutzt dafür höchstens das halbe eingestellte Tempo. Ein Hindernis oder fehlende aktuelle LiDAR-Messungen im Rückraum begrenzen die Rückfahrt.

Mit den Startwerten stehen beide Räder still, sobald die Person zwischen 1,30 und 1,70 m entfernt und zwischen den Linien sichtbar ist. **Folgen** bleibt aktiv und reagiert, wenn die Person einen der Bereiche verlässt. **Komm her** plant den Weg zur ersten bestätigten Position und endet beim ersten gemeinsamen Halt. Für die Ankunft zählt die aktuelle Sichtung der zugeordneten Person. Ein Halt wegen eines Hindernisses oder Sichtverlusts löst keine Ankunftsmeldung aus.

Mit **Erkennungsrate** direkt neben **Tempo** stellst du ein, wie viele neue Bilder der Frontkamera Clanki pro Sekunde höchstens auswertet. Der Regler reicht von 2 bis 8 Bildern/s und startet bei 3. Er gilt für alle Zielpersonen und Aufträge. Bei 2 Bildern/s liegen mindestens 0,5 Sekunden zwischen zwei Auswertungen. Das spart Rechenarbeit, schnell bewegte Personen können sich zwischen den Bildern aber weiter bewegen. LiDAR und Fahrsteuerung behalten ihren eigenen Takt.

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
uv run vision.py calib               # 4 Marken aus Armsicht anklicken -> calib.json
```

Werkzeuge anlernen: Fotos mit `s` im Live-Fenster machen (Werkzeuge jedes Mal anders hinlegen), dann
`uv run vision.py teach snaps/*.jpg` und je Werkzeug hineinklicken (`c` = nicht im Bild). Vorlagen landen in
`models/tool-refs.npz` und werden ergänzt. Voraussetzung: heller, ruhiger Tisch, Werkzeuge berühren sich nicht
und liegen nicht am Bildrand. Knöpfe oben in `table.py` (`DARK_DIFF`, `SAT_MIN`, `MIN_SIM` …).
Kalibrierknöpfe Person: `PERSON_CONF`, `CAM_HFOV`, `PERSON_K`.

### Tischkamera und Greifer einmessen

Im Clanki-Webmenü **Einmessen & Feinjustierung** (`/armcal`) liegen Kamerabild und kartesische Draufsicht nebeneinander. Punkt **1** ist die Schraube an der fernen rechten Ecke aus Sicht des Arms. Hier liegt der Tischursprung **(0, 0) mm**. Im Graphen zeigt **+X** entlang der rechten Tischkante zum Arm, **+Y** rechtwinklig nach links. Die Felder „Arm X/Y/Z“ und die Sperrzonen verwenden weiterhin die Arm-Basis als Bezug. Alle Längen im Menü sind Millimeter.

1. Die Greiferspitze auf die Schraube rechts oben setzen, die Armposition für Punkt **1** übernehmen und dieselbe Schraube im Bild anklicken. Dann im Uhrzeigersinn weitergehen: **2 rechts unten → 3 links unten → 4 links oben**. Neue Profile spiegeln die Kameraansicht horizontal und vertikal. Beide Schalter lassen sich einzeln an die Kameramontage anpassen.
2. Die radiale Krümmung so justieren, dass die Gitterlinien an bekannten geraden Kanten auch *zwischen* den vier Marken stimmen. Mit einem zusätzlichen Prüfpunkt an einer bekannten Stelle die angezeigten X/Y-Werte vergleichen. Vier Eckpunkte allein bestimmen die Linsenkrümmung nicht.
3. **Tischlänge** ist der Abstand von Marke 1 zu 2, **Tischbreite** der Abstand von 1 zu 4. Das Menü übernimmt die Maße aus den eingemessenen Marken. Beim Ändern eines Maßes bleibt Punkt 1 verankert. Für Punkte auf der Tischfläche genügen die vier Marken. Für einen erhöhten Greifer oder Prüfpunkt zusätzlich den senkrechten **Abstand Kamera über Tisch** eintragen. Das Modell korrigiert damit die Perspektive. Bei einer älteren Einmessung wird ein gültiger Abstand aus den bisherigen Bodenhöhen übernommen. Leere Kamera-X/Y-Felder verwenden vorläufig die Tischmitte.
4. Versatz, Backenseite und Greifhöhe am Prüfpunkt einstellen. **Einmessung speichern** übernimmt das Kameramodell und die Mechanik gemeinsam. Für die automatische Messfahrt bestimmt Clanki die Höhe der Tischfläche im Arm-System aus den übernommenen Arm-Z-Werten der vier Marken. Der Greiftest im selben Menü verwendet die gespeicherten Werte und bewegt den Arm erst beim ausdrücklich ausgelösten Test.

Über **3D-Ansicht** lässt sich der Aufbau um die Tischfläche drehen und zoomen. **+Z** zeigt von der Tischfläche nach oben. Die Ansicht zeigt die vier Marken, die Kamera, Prüfpunkt, Greifziel und die gespeicherten oder gerade bearbeiteten Sperrzonen. Bei verfügbarer Armposition stellt sie den Greifer an der zuletzt zurückgemeldeten Position dar. Den Ellbogen rekonstruiert sie aus der Geometrie des RoArm. Fehlen Höhen, kennzeichnet die Ansicht die betroffenen Positionen als XY-Projektionen. Ziehen oder Pfeiltasten drehen das Modell. Mausrad oder ± zoomen, **Ansicht zurücksetzen** stellt den Ausgangsblick wieder her.

Der Ring **Armbasis** markiert den festen Ursprung des Arms in der Draufsicht und im 3D-Modell. Die Legende zeigt seine Koordinaten relativ zum **Tischursprung** an Marke 1. Ohne eingemessene Tischhöhe zeigt sie die XY-Projektion.

Die Kameraansicht zeigt das Rohbild mit dem projizierten Modell. Die Werkzeugerkennung arbeitet mit dem entsprechend entzerrten Bild. Frühere `calib.json`-Dateien bleiben lesbar. In der automatischen Einmessung zeigt der Editor aus der Abbildung errechnete Referenzpunkte, bis vier echte Tischmarken gesetzt werden.

Bei stillstehendem Arm lassen sich Einstellungen auch mit geschlossenem Greifer, bei gelösten Motoren und bei pausierter Erkennung speichern. Ist die Tischkamera offline, verwendet das Menü die Bildgröße aus der letzten Einmessung. Während einer Armbewegung zeigt der Speichern-Knopf den Grund für die Sperre. **Stopp** bricht die automatische Neun-Punkte-Einmessung ab. Der bereits an den Arm gesendete Schritt kann noch auslaufen. Das bisherige Profil bleibt beim Abbruch aktiv.

### Sperrvolumen und Greifer

Unter **Einmessen & Feinjustierung → Sperrzonen** eine Zone benennen und die äußersten Punkte im Arm-Koordinatensystem in mm erfassen. Zwei diagonal gegenüberliegende Ecken reichen aus. Aus den kleinsten und größten X-, Y- und Z-Werten aller Punkte entsteht ein achsenparalleler Quader. Die Draufsicht zeigt seinen Grundriss, die 3D-Ansicht das Sperrvolumen.

- **Armposition hinzufügen** übernimmt die gemessene Position. Zum Führen den Arm festhalten und die Motoren lösen. Bei aktiven Zonen zum Wiederfestsetzen in die angezeigte Freigabeposition zurückführen.
- **Punkt langsam anfahren** fährt einen eingegebenen Punkt ausdrücklich über die gespeicherten Grenzen an. **Punkt neu messen** übernimmt anschließend die tatsächliche Position. **Sperrzonen und Greifer speichern** aktiviert den Entwurf dauerhaft in `calib.json`. Kameramarken und Kamerahöhe werden dafür nicht benötigt.
- **Greiferlänge, Außenbreite, Höhe und Abstand** bestimmen die Hülle zur Kollisionsprüfung. Die Maße müssen den montierten Greifer einschließlich überstehender Teile abdecken. **Öffnungsweite und zulässige Schräglage** bestimmen, welche Werkzeugquerschnitte die Greifprüfung akzeptiert.

Der RoArm-Treiber prüft bei aktiven Zonen vor dem Senden die aktuelle Rückmeldung und den gesamten geplanten XYZ-Weg. Er prüft die Hüllen von Sockel, Oberarm, Unterarm und Greifer einschließlich des Zusatzabstands. Berührung einer Zone sperrt den Befehl. Ungeprüfte Gelenkfahrten bleiben bei aktiver Zone gesperrt. Die Prüfung gilt für Clanki-Befehle am serienmäßigen M2 im Greifermodus. Handführung, Befehle anderer Steuerungen, mechanisches Nachschwingen und die tatsächliche Kontaktkraft liegen außerhalb des Modells. Die Werkbankprüfung am konkreten Aufbau steht aus.

Die Grenzen der Quader werden beim Laden oder Speichern einmal aus den Messpunkten ermittelt. Pro Fahrt deckt die Prüfung den Weg mit Abschnitten von höchstens 12 mm ab und vergleicht die zusammengefassten Gelenk- und Greiferhüllen mit den gespeicherten Quadern. Zusätzliche Lehrpunkte im selben Quader verursachen während der Fahrt keinen zusätzlichen Rechenaufwand. Für einen freien Weg von 119 mm dauerte die reine Geometrieprüfung auf einem AMD64-Entwicklungsrechner rund 0,13 ms bei einer Zone, 0,22 ms bei acht und 0,55 ms bei 32 Zonen (Python 3.12, Median aus sieben Reihen à 150 Aufrufen). Die USB-Rückmeldung kommt hinzu. Eine Zeitmessung auf dem Pi steht aus.

Unter **Steuern** schließt **Greifen** die Backen an Ort und Stelle. Danach zeigt derselbe Knopf **Loslassen**. Zur Handführung den Arm abstützen und daneben **Motoren lösen** wählen. Über **Motoren festsetzen** endet die Handführung. Bei aktiven Sperrzonen führt man den Arm dafür von Hand an die angezeigte Freigabeposition zurück.

Mit **Beim Greifen fahren** lässt sich die Basis beim Schließen der Backen mit dem Steuerkreuz bewegen. In dieser Phase fährt sie nur geradeaus, höchstens 0,05 m/s und nur mit freiem LiDAR-Fahrweg. Vor dem Anheben bremst sie. Die Fahreinstellungen und der Modus der Bildanalyse werden für den nächsten Dienststart gespeichert.

Die Kopfzeile zeigt die Motorverriegelung und bietet **Motoren lösen** oder **Motoren festsetzen**. **Reset** neben **Stopp** startet den Clanki-Dienst nach Bestätigung im Leerlauf neu. Unter **Einmessen & Feinjustierung** zeigt die Live-Anzeige bis zu sechs gemessene Greiferpositionen pro Sekunde.

Für **Fistbump anbieten** den leeren Greifer zunächst mit freien Backen schließen und der Kamera die Hand zeigen. Bei der Meldung **Fistbump bereit** kann die Person den stillstehenden Greifer antippen. Stopp, Handverlust oder Zeitablauf beenden das Angebot. Die Simulation zeigt zusätzlich eine kurze Annäherung mit Abstand.

Die Kopfzeile zeigt neben der Pi-Temperatur die Temperatur der beiden Fahrservos. Links ist Servo 11, rechts Servo 12. Ein Strich steht für einen fehlenden oder veralteten Messwert.

Die **Armlampe** lässt sich unter **Steuern**, in der Konsole mit `light on` und `light off` oder per Sprache schalten. Das Bedienfeld zeigt den zuletzt über USB gesendeten Schaltbefehl.

Webcam eines anderen Rechners übers Netz schicken (Empfänger: `--cam 'udp://[::]:5000?overrun_nonfatal=1&fifo_size=500000'`):

```
ffmpeg -f v4l2 -video_size 1280x720 -i /dev/video0 -c:v libx264 -preset ultrafast -tune zerolatency -g 15 -f mpegts udp://<ziel>:5000
```
