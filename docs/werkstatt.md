# Clanki in der Werkstatt

## Clanki starten

| Ziel | Befehl und Bedienung |
| --- | --- |
| Ablaufsteuerung prüfen | `uv run brain.py` |
| Am Rechner simulieren | `uv run sim.py`. `1`–`6` wählen ein Werkzeug, `C` ruft Clanki, `H` übernimmt das Werkzeug, `S` stoppt den Ablauf. |
| Sprache in der Simulation testen | `uv run sim.py --voice`. „Hey Clanki“ oder Leertaste. Die [ElevenLabs-Einrichtung](../README.md#elevenlabs-agent-einrichten) steht im README. |
| Auf dem Pi mit Textbefehlen starten | `uv run run.py`. Befehle sind u. a. `bring ratchet`, `come`, `follow`, `check-tool ratchet`, `release`, `see`, `stop`, `quit`. |
| Pi mit Sprache und Livebild starten | `CLANKI_TABLE_CAM=0 uv run run.py --voice --http 8080 --full`. Die Live-Ansicht und Kalibrierung öffnen sich unter `http://<pi>:8080`. |

Die [Pi-Einrichtung](../README.md#auf-dem-raspberry-pi-5--ai-hat) und [Kamera-Kalibrierung](../README.md#vision) stehen im README. Die Kamera am Tisch liefert Werkzeugpositionen für den Arm nach Kalibrierung der vier Tischmarken. Für Greifaufträge benötigt Clanki die eingemessene Tischkamera.

[`real_robot.py`](../real_robot.py) nutzt LiDAR, Kameras, Fahrbasis und Greifarm. Die Tischplatte ist fest. Der weiter unten dokumentierte Hub ist ein separater Werkstattentwurf. `stop` setzt den Fahr-Sollwert auf null und beendet den laufenden Auftrag. [`robot.py`](../robot.py) beschreibt die gemeinsame Schnittstelle für den Pi und die Simulation.

## RoArm und Feetech-Servos unter Windows

Die Werkbanksteuerungen laufen separat vom Pi. Beide benötigen Python ab 3.11 mit Tkinter und pyserial. Im Repo-Ordner installieren und jeweils das passende Fenster öffnen.

```powershell
py -3 -m pip install -r requirements-motor-control.txt
& '.\RoArm Control.cmd'  # RoArm-M2-S
& '.\Motor Control.cmd'  # Feetech-Servos
```

Die `.cmd`-Dateien lassen sich auch per Doppelklick starten. Vor Bewegungen den Arbeitsbereich freihalten, die Mechanik abstützen, falls sie absinken kann, und den Stromschalter erreichbar halten. Je USB-Port nur ein Programm öffnen.

### RoArm-M2-S

1. Das originale 12-V-Netzteil anschließen, den Arm einschalten und ein USB-Datenkabel an die mittlere USB-C-Buchse `USB` stecken. Falls kein CP210x-Port erscheint, den [Silicon-Labs-VCP-Treiber](https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers) installieren.
2. In [RoArm Control](../RoArm%20Control.cmd) den COM-Port wählen und `Connect` drücken. `Read pose` liest Gelenkwinkel und die Position des Greifers aus. Auf der Konsole liest `py -3 roarm_control.py --probe COM5` die Pose einmal ohne Bewegung. `COM5` durch den eigenen Port ersetzen.
3. Nach gültiger Pose `Enable 2° jogs` aktivieren. Dann Basis, Schulter, Ellenbogen und Originalgreifer einzeln in Schritten bis 2° bewegen. Das Fenster sendet zeilenweises JSON mit 115.200 Baud. [`roarm_control.py`](../roarm_control.py) liest die Pose mit `T=105` (Antwort `1051`) und sendet einzelne Gelenkziele mit `T=121`.

`Disconnect` und Fensterschließen beenden die USB-Verbindung. Ein bereits gesendeter Bewegungsbefehl kann weiterlaufen. Arm vor Abschalten der Versorgung abstützen. [Waveshare RoArm-M2-S](https://www.waveshare.com/wiki/RoArm-M2-S)

### Feetech ST-3215-C044

1. Den Servo über den Waveshare Bus Servo Adapter (A) anschließen. Für USB den Jumper auf `B` stecken, am Adapter eine externe 7,4-V-Versorgung für den C044 anschließen. [Waveshare-Anschlussbild](https://docs.waveshare.com/Bus_Servo_Adapter_A/Product-Wiring-Example)
2. In [Motor Control](../Motor%20Control.cmd) den COM-Port des Adapters und die Servo-Baudrate wählen (Standard 1.000.000), dann `Motoren suchen`. Die Oberfläche erkennt Waveshare-Adapter automatisch und unterscheidet Servos anhand von COM-Port und ID. Innerhalb eines Busses muss jede ID eindeutig sein. Beim Ändern der ID nur den betreffenden Servo anschließen. `Servo 3` ist die Projektbezeichnung des Hubmotors. Seine tatsächliche Bus-ID zeigt der Scan.
3. Am richtigen Motor `Steuerung freigeben` aktivieren und mit niedriger Drehzahl unbelastet testen. Die Oberfläche startet bei 6 U/min und erlaubt bis 45 U/min. Sie zeigt u. a. Position, Drehzahl, Spannung, Strom und Temperatur. [`motor_bus.py`](../motor_bus.py) prüft vor einer Bewegung unter anderem Modell 777, Fehlerstatus und den erlaubten Spannungsbereich von 5,0 bis 8,4 V.

Unter **Fahren** lassen sich die Motoren dem linken oder rechten Rad sowie einem optionalen Lenkservo zuordnen. Nach der Freigabe fährt man mit WASD oder den Pfeiltasten. Die Zuordnung lässt sich für den nächsten Start speichern.

| Modus | Manuelle Befehle |
| --- | --- |
| `0` Winkel | Absolute oder relative Winkel innerhalb der Firmwaregrenzen. `Position danach halten` lässt die Haltekraft nach der Bewegung aktiv. |
| `3` Rotation | Relative Grad oder Umdrehungen bis ±7 Umdrehungen pro Befehl. Die Oberfläche löst die Haltekraft nach der Bewegung. |

`Stopp` und `Alle stoppen` lösen die Haltekraft. Eine vertikale Last deshalb zuerst abstützen. Beim Schließen der Oberfläche kann die Haltekraft eines bereits beendeten Winkelbefehls aktiv bleiben. Modus und Bus-ID werden im Servo gespeichert. Vor einem Moduswechsel die Winkelgrenzen notieren, wenn sie mechanisch relevant sind.

Ein Scan über PowerShell oder eine Prüfung mit `-WhatIf` bewegt den Servo nicht. COM-Port und ID anpassen. Die Prüfung erwartet Winkelmodus `0`.

```powershell
.\waveshare_motors.ps1 -Port COM7
.\waveshare_motors.ps1 -Port COM7 -Jog -Id 1 -Degrees 5 -WhatIf
py -3 -m unittest discover -s tests -p 'test_motor*.py' -v
```

Die Python-Tests verwenden einen simulierten seriellen Bus. [Feetech-Datenblatt zum C044](https://files.seeedstudio.com/products/Feetech/101090141_Feetech_ST-3215-C044_Datasheet.pdf)

## 3D-Druck und Montage

| Baugruppe | Aufbau und erste Passprobe | Dateien |
| --- | --- | --- |
| Räder direkt am Horn | Ø 60/80/100/120 mm, 24 mm breit, PETG-Kern und TPU-95A-Reifen. Für leichte Prüfstandversuche zuerst die 20,25-mm-Hornlehre drucken. | [Montage](../printable_wheels/PRINT_AND_ASSEMBLY.txt) · [STLs](../printable_wheels/STL) · [Generator](../printable_wheels/generate_wheels.py) |
| Radhalter mit Gleitlager | 60-mm-Rad für Roll- und Passproben. Gedruckte 16-mm-Achse mit 17-mm-Sechskant, zuerst 16,60-mm-Probering drucken. | [Montage](../slip_wheels/PRINT_AND_ASSEMBLY.txt) · [STLs](../slip_wheels/STL) · [Generator](../slip_wheels/build_slip.py) |
| Radhalter mit Kugellagern | Pro Rad eine 8-mm-Stahlachse, zwei 608-2RS-Lager, zwei Pololu-2693-Naben und eine Oldham-Kupplung zum C044. Die Radlast geht über die Lager ins Chassis. Zuerst 22,20-mm-Lagersitz und eine Ecke testen. | [Montage](../wheel_mounts/PRINT_AND_ASSEMBLY.txt) · [STLs](../wheel_mounts/STL) · [Generator](../wheel_mounts/generate_mounts.py) |
| RoArm-Hub | TR8×2-Spindel, zwei Ø 12-mm-Führungswellen, vier LM12UU und C044-Hubantrieb. Für 100 mm Hub sieht der Entwurf 265 mm Innenabstand, 330 mm lange Führungswellen und eine 260-mm-Spindel vor. | [Montage](../clanki_lift/PRINT_AND_ASSEMBLY.txt) · [STLs](../clanki_lift/STL) · [Generator](../clanki_lift/lift.py) |

Gleit- und Kugellagerhalter verwenden die passenden TPU-Reifen aus [den Rad-STLs](../printable_wheels/STL). Die Montageanleitungen enthalten Stücklisten, Druckeinstellungen und Passproben. Die Teile wurden digital geprüft. Reale Passung, Belastbarkeit und die Auslegung für 20 kg sind offen.

Der Hubentwurf sieht den geschlossenen Drehzahlmodus `1` vor. Dafür fehlt im Projekt eine Steuerung, die unten referenziert, beide Öffner-Endschalter auswertet und bei Endschalter, verlorenem Feedback oder auffälligem Strom stoppt. Mechanische Anschläge, unabhängig abschaltbare Versorgung und eine Abstützung für stromlose Arbeiten gehören zum Aufbau. Der RoArm behält seine eigene Stromversorgung.
