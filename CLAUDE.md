# Clanki

Fahrender Werkstatt-Companion für einen 47-h-Hackathon: Sprache → Ablaufsteuerung → Roboter. Ziel ist **ein** robuster Demo-Ablauf („Hey Clanki, bring mir die Ratsche“), kein Produkt. Entscheidungen samt Begründung und verworfenen Wegen: `docs/entscheidungen.md`, lesen, bevor du eine davon änderst.

## Arbeitsweise

- Der Vertrag ist die `Robot`-Klasse in `robot.py`. Hardware-Code implementiert sie; alles darüber spricht nur mit ihr. So bleibt `FakeRobot` + `sim.py` der Ort, an dem man den ganzen Ablauf ohne Hardware testet. Halte die Sim lauffähig.
- Jede Datei mit Logik hat einen Selbsttest; vor „fertig“ laufen alle grün:
  `uv run brain.py`, `uv run vision.py test`, `uv run voice.py`, `uv run greifen.py`, `uv run roarm.py test`.
- Physikalische Werte (Sichtfeld, Schwellen, Abstände, Tischmarken) stehen als benannte Konstanten oben in der Datei mit Kommentar „Kalibrierknopf“, weil sie am echten Roboter nachgestellt werden.
- Bewusste Abkürzungen markieren: `# ponytail: <Grenze>, <wann ausbauen>`.
- Texte an Nutzer und Team auf Deutsch; Werkzeug-IDs englisch (`robot.TOOLS`), weil sie Tool-Parameter des Agenten sind.

## Stolpersteine

- Werkzeugliste ändern = `robot.TOOLS`, Prompt in `setup_agent.py` und Agent neu anlegen; angelernte Vorlagen (`models/tool-refs.npz`) tragen dieselben Namen.
- Werkzeugerkennung (`table.py`) braucht hellen Tisch, Werkzeuge ohne Berührung und nicht am Bildrand. Neue Werkzeuge per `uv run vision.py teach snaps/*.jpg` anlernen.
- Zielrechner ist ein Raspberry Pi 5 mit Hailo-8; Torch läuft dort nur auf der CPU. Teures (DINOv2) nur auf Anfrage rechnen, nicht pro Frame.
- Video-Streams: immer nur das neueste Bild auswerten (`vision.open_source`), sonst wächst die Verzögerung.
- Secrets (`ELEVENLABS_API_KEY`) nur in `.env`; `voice.load_env()` liest sie. Das SDK liest die Variable schon beim Import, darum den Key ausdrücklich an `ElevenLabs(api_key=…)` übergeben.
- Auf dem Pi belegt der Dienst `clanki` (systemd --user) Kameras, LiDAR und Arm. Vor Skripten von Hand: `systemctl --user stop clanki`, sonst „Port belegt“/„Device unavailable“.
- LiDAR und RoArm hängen beide an USB-Seriell: Ports nie fest annehmen, beide suchen ihren Port per Antwort.
