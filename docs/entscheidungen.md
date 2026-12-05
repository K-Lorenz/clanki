# Entscheidungen

Stand: Hackathon, 47 h. Jede Zeile: was entschieden ist und warum.

## Ziel der Demo

Ein durchgehender Ablauf: *„Hey Clanki, bring mir die Ratsche.“* → Clanki fährt zur Person → greift dort erst das Werkzeug vom eigenen Tisch → Tisch hoch → Arm reicht es → loslassen erst auf „hab's“/„danke“ oder Knopf. Alles, was in diesem Ablauf nicht vorkommt, ist optional.

## Hardware

| Teil | Wahl | Warum |
|---|---|---|
| Hauptrechner | Raspberry Pi 5, 8 GB + AI HAT+ 26 TOPS (Hailo-8) | kein Jetson vorhanden; Personenerkennung läuft auf dem Hailo, Rest auf der CPU |
| Kameras | 2 × Joy-it RB-Camera-JT-V2-120 (IMX219, 120°) | vorne: weiter Blick findet die Person schneller. Tisch: braucht **Entzerrung** (Schachbrett), sonst liegt der Greifpunkt am Rand daneben |
| Kamerakabel | Pi 5 hat 22-polige Buchsen | 15→22-Pin-Kabel pro Kamera nötig |
| Arm | Waveshare RoArm-M2 | fertig, ESP32 mit eigener Ansteuerung; kleines Werkzeuggewicht, **kein drehbares Handgelenk** (prüfen) → Werkzeuge radial zur Arm-Basis legen |
| Fahrbasis, Tisch | offen | Vorschlag: Differentialantrieb, Linearaktuator mit Endschaltern, 3 feste Höhen |
| Sensoren | LiDAR + Kameras | LiDAR für Abstand/Hindernisse, Kamera für Richtung zur Person |

## Software

| Thema | Entscheidung | Warum / verworfen |
|---|---|---|
| Framework | schlankes Python, kein ROS | niemand im Team kann ROS; TF/Nav2/DDS-Debugging am echten Roboter frisst in 47 h zu viel |
| Simulation | `FakeRobot` + pygame-Draufsicht | gleicher Vertrag wie die Hardware; Gazebo/Webots/Isaac verworfen (Aufwand) |
| Sprache | ElevenLabs Agents Platform mit Client-Tools | Spracherkennung, LLM, Sprachausgabe und Turn-Taking in einem; eigene Whisper-Kette verworfen |
| Wake-Word | openWakeWord lokal, „hey clanki“ (Platzhalter: „hey jarvis“), Leertaste als Notlösung | Agent würde in der lauten Halle sonst auf jedes Gespräch anspringen |
| Stopp | „stopp/stop/halt“ im Transkript hält sofort an, ohne LLM | Latenz und Sicherheit |
| Lange Aktionen | Tools starten nur und antworten sofort; Ergebnis kommt als `[Status vom Roboter] …` in die Session | Agent hängt nicht 20 s im Tool-Call |
| Fahren | reaktiv: freier, roboterbreiter Korridor Richtung Person; Person kurz aus dem Bild → letzte Position fortschreiben | A* auf der SLAM-Karte erst, wenn Räume mit Sackgassen dazukommen |
| Selbstortung | eigenes LiDAR-SLAM (`slam.py`): Rasterkarte 5 cm, Scan-Matching grob → fein, ohne Radsensoren | am echten Raum getestet: Karte sauber, Pose folgt. Ohne Odometrie nur langsame Bewegung; kein Loop-Closure |
| Tempo | 0,8 m/s frei, ab 1,5 m abbremsen, Stopp bei 0,4 m, Hardware-Not-Aus | schnell genug für die Demo, vertretbar neben Menschen |
| Nutzer-Ortung | Kamera (Richtung) + LiDAR (Abstand) | WLAN/BLE-RSSI ist in Hallen 2–5 m ungenau und springt |
| Person erkennen | YOLO auf dem Hailo (Klasse „person“) | am Laptop vorerst YOLOE mit Text-Prompt „person“ |
| Werkzeuge erkennen | OpenCV trennt sie vom hellen Tisch, DINOv2 erkennt sie an angelernten Vorlagen (`table.py`) | YOLOE mit Text-Prompts verwechselte die ähnlichen Werkzeuge (rot-schwarze Griffe), YOLOE mit Bild-Prompts ebenso; DINOv2-Wiedererkennung: 20/21 richtig |
| Werkzeuge ablegen | flach, ohne Berührung, in markierter Zone, radial zur Arm-Basis | Bin-Picking aus einer Kiste ist in 47 h unrealistisch |
| Greifpunkt | dickste Stelle nahe dem Schwerpunkt (Distanztransformation), Winkel aus lokaler Hauptachse; Pixel → Arm-mm per Homographie aus der Einmessseite (`/armcal`), Versatz + Greifhöhe in `/armtest` | Rechteckmitte lag bei Zange/Schlüssel neben dem Werkzeug |
| Schräg liegendes Werkzeug | (am Arm noch ungetestet) selbst geradeschubsen (`vision.push_plan`, `roarm.push`): Greifer zu, ein Ende quer zur Achse schieben, bis zu 2×, dann erst um Hilfe bitten | Greifer hat kein Handgelenk, das Werkzeug muss ungefähr in Armrichtung liegen |

## Gelernt

- **Greifen prüfen und lehren mit `greifserie.py`** (Dienst vorher stoppen): `tisch` ertastet die Tischhöhe (05.12.: −120 mm statt eingetragener −114). Die automatische Einmessung (`/armcal` „automatisch“) lag auf Greifhöhe 40–55 mm daneben → von Hand einmessen. `lehren` (Browser, Port 8081) lässt den Arm vor dem Zugreifen warten: Steuerkreuz in Bildrichtung oder „Arm locker“ und von Hand führen. Ergebnis aus 6 von Hand geführten Runden: Armmitte 14,5 mm **links** und 14,6 mm Richtung Arm neben dem Griffpunkt, Backen auf Tischhöhe (`grip_side_mm`, `grip_along_mm`, `grab_table_mm = 3`). Ratsche: feste Griffstelle 121 mm vom Kopfende (`vision.FIXED_GRASP_MM`) statt angelerntem Punkt (sprang 91–116 mm). Danach 10/10 gehalten, getroffene Stelle im Mittel 121,8 mm, Streuung ±8 mm (gemessen nach Ziehen + Loslassen, also eher zu hoch). Irrwege: Pfeil-Korrekturen ohne Anheben (Servo-Spiel verschluckte 1–2 mm, Seite kam falsch herum heraus), Einmessen per Ablegen/Wiederaufnehmen (Greifer hält nicht am angelernten Punkt).

- **YOLOE-26 vergibt pro Bildbereich nur eine Klasse.** Ein Werkzeug vor einer Person ging als „person“ unter → Person- und Werkzeugerkennung getrennt.
- Text-Prompts liefern für Werkzeuge Konfidenzen von 0,05–0,5 und verwechseln Namen; für bestimmte, einzelne Werkzeuge taugt Wiedererkennung an Vorlagen deutlich besser.
- Video übers Netz: Erkennung langsamer als die Kamera → Bilder stauen sich, Verzögerung wächst. Lösung: Lese-Thread hält nur das neueste Bild.

- Wake-Word „hey clänki“ (ä wie engl. „clanky“; Modell bleibt `models/hey_clanki.onnx`): openWakeWord-Pipeline, ~28k synthetische Positive (LibriTTS + deutsche MLS/Pavoque + L2-ARCTIC/VCTK), Negative aus dem ersten Lauf übernommen. Auf fremden Stimmen 58 % Treffer bei 0,5, 66 % bei 0,3, 0/240 Fehlauslöser (altes „Klanki“-Modell: 39 %, 4 Fehlauslöser). „Hey Klanki“ löst noch etwa jedes zweite Mal aus.

## Offen

- Personenerkennung auf den Hailo portieren (Pi 5 aufsetzen).
- Entzerrung der Tischkamera (120°-Optik).
- `Robot`-Implementierung für die echte Hardware (Fahrbasis, Tisch, RoArm-M2).
- Tischmarken nachmessen (`TABLE_MARKS`) und kalibrieren.
