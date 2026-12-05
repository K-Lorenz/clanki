# Greifen: Stand und Übergabe (05.12.2026 abends)

Ziel (Quality Gate): Der Greifer trifft an der Ratsche immer dieselbe Stelle, egal wo sie liegt. Ob er sie hochheben kann, ist zweitrangig, weil der Greifer schwach ist.

## Stand

- **10/10 gegriffen**, getroffene Stelle im Mittel 121,8 mm vom Ratschenkopf (Ziel 121 mm), Streuung ±8 mm.
- Das 8-mm-Gate ist formal knapp nicht erreicht. Gemessen wird erst nach dem Ziehen und Loslassen, also ist die Streuung eher zu hoch angesetzt.
- Konrad hat beim Zuschauen „gut jetzt“ gesagt.

Was die Werte bestimmt, alles in `calib.json` auf dem Pi:

| Wert | Stand | Woher |
|---|---|---|
| `H` | von Hand eingemessen (`/armcal`, vier Kreuze) | die automatische Einmessung lag 40–55 mm daneben |
| `z_table_mm` | −120.2 | mit dem Arm ertastet (`greifserie.py tisch`) |
| `grab_table_mm` | 3 | Backen auf Tischhöhe (= Tischschutz) |
| `grip_side_mm` | +14.5 | Armmitte 14,5 mm **links** neben dem Griffpunkt (feste Backe) |
| `grip_along_mm` | −14.6 | Armmitte 14,6 mm Richtung Arm-Basis |

Die Griffstelle der Ratsche ist fest auf 121 mm vom Kopfende gesetzt (`vision.FIXED_GRASP_MM`), nicht mehr der angelernte Punkt. Der angelernte Punkt sprang zwischen 91 und 116 mm.

Die Werte für Seite, Längsversatz und Höhe stammen aus 6 Runden, in denen der Greifer von Hand geführt wurde (siehe unten). Dort sitzt der Griff unter der linken Hälfte des schwarzen Blocks, auf der Seite der Klappbacke.

## Werkzeug: `greifserie.py`

Vorher immer den Dienst anhalten, denn Arm und Kamera gehören sonst ihm. Danach wieder starten.

```sh
netbird ssh clanki@clanki.netbird.klzdev
cd ~/clanki && systemctl --user stop clanki
.venv/bin/python greifserie.py tisch      # Tischhöhe ertasten (5 Punkte)
.venv/bin/python greifserie.py 10         # 10 Runden automatisch, Gate am Ende
.venv/bin/python greifserie.py lehren 10  # Lehrmodus im Browser: http://clanki.netbird.klzdev:8081
systemctl --user start clanki
```

- **Automatische Runden:** Ratsche erkennen, greifen, flach an eine zufällige Stelle ziehen (angehoben fällt sie oft raus), loslassen, nachmessen, wo gegriffen wurde.
- **Lehrmodus:** Der Arm wartet vor dem Zugreifen. Man kann ihn per Steuerkreuz in Bildrichtung schieben oder mit „Arm locker“ von Hand führen (vorher festhalten!) und dann „Fest + übernehmen“ drücken. Bewertungen gehen per Chip.
- **Ablage:** Jede Runde landet mit Bildern in `grasplog/serie-<zeit>/runden.jsonl`. Darin steht unter `lehren_verschoben_mm` die Korrektur und unter `arm_ende_mm` die echte Armposition.
- **Selbsttest ohne Hardware:** `uv run greifserie.py test`.

## Offen

1. **Gate unter 8 mm bringen.** Die Querlage streute in den Lehr-Runden ±7 mm, obwohl die Bilder gleich aussahen. Vermutlich ist die Einmessung je nach Tischstelle unterschiedlich genau. Weitere Lehr-Runden auf verschiedenen Tischseiten fahren und daraus einen lageabhängigen Versatz rechnen.
2. **Hand-Übergabe am Arm prüfen.** Seit `CAM_YAW = 180` sucht der Arm die Hand hinter sich, das ist noch ungetestet. Der Arm schwenkt dabei etwa 180°, also beim ersten Mal daneben stehen. Landet er zu weit weg oder zu nah, muss in `real_robot.CAM_IN_ARM` vermutlich das Vorzeichen von x getauscht werden (−0,33).
3. **Schubsen ist ungetestet.** Schräg liegende Werkzeuge schiebt der Arm vor dem Greifen selbst gerade (`vision.push_plan`, `roarm.push`), das ist aber nie am Arm gelaufen.
4. **Herausfallen beim Anheben.** Das Werkzeug fällt nach dem Anheben raus, weil der Greifer am Lastanschlag steht (torH −300). Das ist ein Greifer-Problem und noch nicht gelöst.

## Irrwege, damit sie keiner wiederholt

- **Pfeil-Korrekturen ohne Anheben:** Das Servo-Spiel verschluckte unten 1–2-mm-Schritte, dadurch kam die Seite falsch herum heraus. Seitdem hebt der Arm bei jedem Pfeil kurz an.
- **Einmessen per Ablegen und Wiederaufnehmen** (`greifserie.py einmessen`): Der Greifer hält die Ratsche nicht am angelernten Punkt, und beim Ablegen verrutscht sie.
- **Messung „Luft feste Backe“:** Sie ging von der falschen Backenseite aus und ist wieder entfernt.

## Sicherungen auf dem Pi

- `calib.json.vor-*`: alle früheren Stände der Einmessung
- `~/vor-greifserie/`: `real_robot.py`, `roarm.py` und `brain.py` vom Stand vor diesem Branch
