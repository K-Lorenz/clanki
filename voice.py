"""Wake-Word lokal (openWakeWord), danach ElevenLabs-Agent mit Client-Tools.

Env (aus .env im Projektordner): ELEVENLABS_API_KEY, ELEVENLABS_AGENT_ID, optional CLANKI_WAKEWORD (Pfad zu .onnx).
"""
import os
import random
import re
import threading
import time

import numpy as np
import openwakeword
import pyaudio
from elevenlabs.client import ElevenLabs
from elevenlabs.conversational_ai.conversation import AudioInterface, ClientTools, Conversation, ConversationInitiationData
from openwakeword.model import Model

from emote_audio import FRAME_BYTES, RATE

# "hey clanki" (selbst trainiert, siehe docs/entscheidungen.md); "hey jarvis" nur als Rückfall
_OWN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models/hey_clanki.onnx")
WAKEWORD = os.environ.get("CLANKI_WAKEWORD") or (_OWN if os.path.exists(_OWN) else os.path.join(
    os.path.dirname(openwakeword.__file__), "resources/models/hey_jarvis_v0.1.onnx"))
THRESHOLD = 0.4  # Kalibrierknopf: 0.3 wenn echte Stimmen überhört werden (Test: 0 Fehlauslöser bis 0.3)
STOP_WORDS = ("stopp", "stop", "halt")
# Bei der Übergabe sofort loslassen, ohne Umweg übers Sprachmodell
RELEASE = re.compile(r"\b(lass los|loslassen|los lassen|hab's|hab es|hab ich|hab sie|hab ihn|nimm weg|kannst loslassen)\b")
# Wegschicken ohne Umweg übers Sprachmodell: Session sofort zu. Dazu kurze Danksagungen ("Danke Clanki"),
# aber nicht "Danke, bring mir noch …".
DISMISS = re.compile(r"\b(tschüss|tschüs|tschau|ciao|bye|das war'?s|das wär'?s|passt schon|schon gut|nichts mehr|"
                     r"brauch nichts|geh weg|hau ab|verschwinde|ruhe|sei still|klappe|bis später|bis dann|(das )?reicht( schon)?)\b")
# Begrüßung je Session neu ausgewürfelt (Agent: first_message = {{greeting}}), damit er nicht immer "Ja?" sagt
GREETINGS = ["Ja...? Was ist denn?", "Schon wieder ich...? Was brauchst du?", "Ich... ich hör dir zu...",
             "Ja... ich bin da. Wie immer...", "Was soll ich denn holen...?", "Clänki... zu Diensten... seufz.",
             "Ach... du schon wieder. Was darf's sein?", "Ich hör dich... leider."]
ENV = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".env")


def load_env():
    """.env in os.environ übernehmen (vorhandene Variablen gewinnen). Muss vor dem ElevenLabs-Client laufen."""
    if os.path.exists(ENV):
        for line in open(ENV):
            key, sep, value = line.strip().partition("=")
            if sep and not key.startswith("#"):
                os.environ.setdefault(key.strip(), value.strip().strip('"\''))


class FaceAudioInterface(AudioInterface):
    def __init__(self, brain, audio):
        self.brain = brain
        self.audio = audio
        self.mic = None
        self.device = None

    def start(self, input_callback):
        def capture(data, _frames, timing, _status):
            duration = len(data) / (RATE * FRAME_BYTES)
            adc_time = timing["input_buffer_adc_time"]
            elapsed = timing["current_time"] - adc_time if adc_time else duration
            started = time.monotonic() - max(elapsed, duration)
            input_callback(self.audio.filter_mic(data, started))
            return None, pyaudio.paContinue

        self.device = pyaudio.PyAudio()
        try:
            self.mic = self.device.open(format=pyaudio.paInt16, channels=1, rate=RATE,
                                        input=True, frames_per_buffer=4000, stream_callback=capture)
        except Exception:
            self.stop()
            raise

    def stop(self):
        try:
            if self.mic is not None:
                self.mic.close()
                self.mic = None
        finally:
            if self.device is not None:
                self.device.terminate()
                self.device = None
            self.interrupt()

    def output(self, audio):
        self.audio.speech(audio)

    def interrupt(self):
        self.audio.interrupt()
        self.brain.speak_audio(0)


class Voice:
    def __init__(self, brain, *, audio, log=print):
        self.brain, self.log = brain, log
        self.audio = audio
        audio.on_speech = brain.speak_audio
        load_env()
        self.client = ElevenLabs(api_key=os.environ["ELEVENLABS_API_KEY"])
        self.agent_id = os.environ["ELEVENLABS_AGENT_ID"]
        self.wakeword = Model(wakeword_model_paths=[WAKEWORD])
        self.trigger = threading.Event()
        self.conv = None
        self._speaking = threading.Lock()
        try:  # Statusmeldungen mit derselben Stimme wie der Agent
            tts = self.client.conversational_ai.agents.get(self.agent_id).conversation_config.tts
            self.voice_id, self.tts_model = tts.voice_id, tts.model_id
        except Exception as e:
            self.voice_id = None
            self.log(f"Agent-Stimme nicht abrufbar, Statusmeldungen nur im Log: {e}")

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def wake(self):
        """Wie das Wake-Word, für Taste/Knopf (Push-to-Talk-Notlösung)."""
        self.trigger.set()

    def report(self, text):
        """Statusmeldung vom Roboter: selbst aussprechen (auch ohne offenes Gespräch) und den Agenten still
        informieren. Über den Agenten ging das schief: Nachrichten, während er noch spricht, verwarf er."""
        conv = self.conv
        if conv:
            try:
                conv.send_contextual_update(f"[Status vom Roboter, schon gesagt] {text}")
            except RuntimeError as e:
                self.log(f"Status ging nicht an den Agenten: {e}")
        if self.voice_id:
            threading.Thread(target=self._speak, args=(text,), daemon=True).start()

    def _speak(self, text):
        with self._speaking:  # Gleichzeitig eintreffende Statusmeldungen nacheinander synthetisieren.
            try:
                pcm = b"".join(self.client.text_to_speech.convert(
                    self.voice_id, text=text, model_id=self.tts_model, output_format="pcm_16000"))
                self.audio.speech(pcm, status=True)
            except Exception as e:  # Netz/Audio weg: nicht den Roboter stören
                self.log(f"(nicht gesprochen: {e}) {text}")

    def _tools(self):
        b = self.brain
        t = ClientTools()
        t.register("bring_tool", lambda p: b.bring(p.get("tool", "")))
        t.register("come_here", lambda p: b.come())
        t.register("set_table", lambda p: b.set_table(p.get("level", "")))
        t.register("release", lambda p: b.release())
        t.register("stop", lambda p: b.stop())
        t.register("what_do_you_see", lambda p: b.describe())
        return t

    def _heard(self, text):
        self.log(f"Du: {text}")
        low = text.lower()
        if any(w in low for w in STOP_WORDS):
            self.brain.stop()  # ohne Umweg übers Sprachmodell
        # Das Mikro hängt oft Hintergrundgespräche davor: nur der letzte Satz zählt
        last = ([s for s in re.split(r"[.!?…]+", low) if s.strip()] or [""])[-1]
        thanks = re.search(r"\b(danke|dankeschön|merci)\b", last) and len(last.split()) <= 4
        offering = self.brain.state == "HANDOVER" or getattr(self.brain.robot, "arm", None) == "handover"
        if offering and RELEASE.search(last):
            self.brain.release()
        if DISMISS.search(last) or thanks:
            conv = self.conv
            if self.brain.state in ("HANDOVER", "RELEASE"):
                if "danke" in low:
                    self.brain.release()  # "Danke" bei der Übergabe: loslassen, sobald man zugreifen konnte
                # Gespräch erst nach der Übergabe beenden: "danke" kommt oft, bevor man das Werkzeug hat
                self.log("(Gespräch endet nach der Übergabe)")
                threading.Thread(target=self._end_after_handover, args=(conv,), daemon=True).start()
                return
            self.log("(weggeschickt, warte auf Wake-Word)")
            if conv:
                conv.end_session()  # Roboter arbeitet weiter, nur das Gespräch ist zu

    def _keep_alive(self, conv):
        """Solange der Roboter an einem Auftrag arbeitet oder etwas hinhält: ElevenLabs "Nutzer ist da" melden,
        damit das Stille-Ende (15 s) das Gespräch nicht mitten in der Übergabe beendet ("lass los" muss ankommen)."""
        while self.conv is conv:
            time.sleep(4)
            busy = self.brain.state != "IDLE" or getattr(self.brain.robot, "arm", None) == "handover"
            if busy and self.conv is conv:
                try:
                    conv.register_user_activity()
                except Exception:
                    return  # Gespräch ist schon zu

    def _end_after_handover(self, conv, timeout=30.0):
        end = time.monotonic() + timeout
        while self.brain.state in ("HANDOVER", "RELEASE") and time.monotonic() < end:
            time.sleep(0.2)
        time.sleep(1.0)  # "Bitte schön" u. Ä. noch ausreden lassen
        if conv is not None and self.conv is conv:
            self.log("(Übergabe fertig, Gespräch beendet)")
            conv.end_session()

    def _loop(self):
        while True:
            try:
                self._wait_for_wake()
                self.brain.set_listening(True)
                self.audio.wake(self.brain.face)
                self.log("Clanki hört zu …")
                self.conv = Conversation(
                    self.client, self.agent_id, requires_auth=True,
                    config=ConversationInitiationData(dynamic_variables={"greeting": random.choice(GREETINGS)}),
                    audio_interface=FaceAudioInterface(self.brain, self.audio),
                    client_tools=self._tools(),
                    callback_agent_response=lambda r: self.log(f"Clanki: {r}"),
                    callback_user_transcript=self._heard,
                )
                self.conv.start_session()
                threading.Thread(target=self._keep_alive, args=(self.conv,), daemon=True).start()
                self.conv.wait_for_session_end()
                self.log("Session beendet, warte auf Wake-Word.")
                continue
            except Exception as e:  # Mikro kurz belegt, Netz weg …: nicht still sterben, gleich nochmal
                self.log(f"Sprache gestört, neuer Versuch: {e}")
            finally:
                self.conv = None
                self.brain.set_listening(False)
            time.sleep(2)

    def _wait_for_wake(self):
        pa = pyaudio.PyAudio()
        stream = pa.open(rate=RATE, channels=1, format=pyaudio.paInt16, input=True, frames_per_buffer=1280)
        try:
            while not self.trigger.is_set():
                data = stream.read(1280, exception_on_overflow=False)
                started = time.monotonic() - len(data) / (RATE * FRAME_BYTES)
                frame = np.frombuffer(self.audio.filter_mic(data, started), dtype=np.int16)
                if max(self.wakeword.predict(frame).values()) > THRESHOLD:
                    break
        finally:
            stream.close()
            pa.terminate()
            self.wakeword.reset()
            self.trigger.clear()


if __name__ == "__main__":
    # Selbsttest ohne ElevenLabs: Tool-Handler landen bei der Ablaufsteuerung.
    from types import SimpleNamespace

    from brain import Brain
    from robot import FakeRobot

    brain = Brain(FakeRobot(), say=lambda t: None)
    tools = Voice._tools(SimpleNamespace(brain=brain)).tools
    call = lambda name, **p: tools[name][0](p)
    assert "hole" in call("bring_tool", tool="ratchet")
    assert "nicht auf dem Tisch" in call("bring_tool", tool="hammer")
    assert "Unbekannte Höhe" in call("set_table", level="ganz oben")
    assert "ratchet" in call("what_do_you_see")
    for name in ("come_here", "release", "stop"):
        call(name)
    ended = []
    v = SimpleNamespace(brain=brain, log=lambda t: None, conv=SimpleNamespace(end_session=lambda: ended.append(1)))
    Voice._heard(v, "Stopp, sofort!")
    assert brain.q.queue[-1] == ("stop", None) and not ended
    for text in ("Bring mir die Ratsche", "Danke, und jetzt bring mir noch die Zange", "Was ist das für ein Schraubenzieher?"):
        Voice._heard(v, text)
    assert not ended, "normale Sätze dürfen die Session nicht beenden"
    for text in ("Danke, das war's.", "Tschüss Clanki", "Passt schon.", "Ruhe jetzt!", "Brauch nichts mehr",
                 "Danke Clanky.", "Hab's, danke",
                 "Because there is the beginning and the end. It's company .Okay, danke, Clanky, das reicht."):
        Voice._heard(v, text)
    assert len(ended) == 8, ended
    Voice._heard(v, "Tschüss, sagt der Nachbar. Bring mir bitte die Ratsche")
    assert len(ended) == 8, "nur der letzte Satz zählt"
    brain.state = "HANDOVER"
    v._end_after_handover = lambda conv: ended.append("später")  # im Test nicht warten
    Voice._heard(v, "Danke, tschüss")
    assert brain.q.queue[-1] == ("release", None)
    time.sleep(0.1)  # läuft im eigenen Thread
    assert ended[-1] == "später", "während der Übergabe nicht sofort auflegen"
    brain.q.queue.clear()
    Voice._heard(v, "Okay, lass los")
    assert brain.q.queue[-1] == ("release", None), "loslassen auf Befehl"
    print("ok")
