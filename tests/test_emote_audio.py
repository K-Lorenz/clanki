import unittest
import wave

from emote_audio import CUE_NAMES, FRAME_BYTES, GAP_FRAMES, RATE, SOUND_DIR, EmoteAudio


class EmoteAudioTests(unittest.TestCase):
    def setUp(self):
        self.audio = EmoteAudio()
        self.audio._stream = object()  # PCM-Callback ohne Audiogerät testen.
        self.cue = b"\x01\x00"
        self.other_cue = b"\x02\x00"
        self.speech = b"\x03\x00"
        self.audio._sounds = {"happy": self.cue, "curious": self.other_cue, "wake": self.cue}

    def render(self, frames=1):
        return self.audio._render(frames, delay=0)

    def test_face_change_plays_once_and_respects_gap(self):
        self.audio.face("happy")
        self.assertEqual(self.render(), self.cue)
        self.audio.face("happy")
        self.assertEqual(self.render(GAP_FRAMES), bytes(GAP_FRAMES * FRAME_BYTES))
        self.assertEqual(self.render(), bytes(FRAME_BYTES))
        self.audio.face("curious")
        self.assertEqual(self.render(), self.other_cue)

    def test_speech_waits_for_cue_and_cue_waits_for_speech(self):
        self.audio.face("happy")
        self.assertEqual(self.render(), self.cue)
        self.audio.speech(self.speech * 2)
        self.audio.face("curious")
        self.assertEqual(self.render(GAP_FRAMES), bytes(GAP_FRAMES * FRAME_BYTES))
        self.assertEqual(self.render(), self.speech)
        self.assertEqual(self.render(), self.speech)
        self.assertEqual(self.render(GAP_FRAMES), bytes(GAP_FRAMES * FRAME_BYTES))
        self.assertEqual(self.render(), self.other_cue)

    def test_obsolete_cue_and_interrupted_speech_are_discarded(self):
        self.audio.speech(self.speech)
        self.audio.face("happy")
        self.audio.face("idle")
        self.audio.interrupt()
        self.assertEqual(self.render(), bytes(FRAME_BYTES))

    def test_wake_precedes_first_reply(self):
        self.audio.wake("listening")
        self.audio.speech(self.speech)
        self.assertEqual(self.render(), self.cue)
        self.assertEqual(self.render(GAP_FRAMES), bytes(GAP_FRAMES * FRAME_BYTES))
        self.assertEqual(self.render(), self.speech)

    def test_interruption_drops_agent_audio_but_preserves_robot_status(self):
        self.audio.speech(self.speech * 2)
        self.audio.speech(self.other_cue * 2, status=True)
        self.audio.speech(self.speech)
        self.assertEqual(self.render(), self.speech)
        self.audio.interrupt()
        self.assertEqual(self.render(3), self.other_cue * 2 + bytes(FRAME_BYTES))

    def test_preview_plays_each_shipped_cue_with_a_half_second_gap(self):
        clips = []
        for name in CUE_NAMES:
            with self.subTest(name=name), wave.open(str(SOUND_DIR / f"{name}.wav"), "rb") as wav:
                self.assertEqual((wav.getframerate(), wav.getsampwidth(), wav.getnchannels()),
                                 (RATE, FRAME_BYTES, 1))
                clips.append(wav.readframes(wav.getnframes()))
        with wave.open(str(SOUND_DIR / "preview.wav"), "rb") as preview:
            self.assertEqual(preview.readframes(preview.getnframes()),
                             bytes(GAP_FRAMES * FRAME_BYTES).join(clips))
