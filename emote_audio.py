"""Sprachblöcke und kurze Geräusche über denselben Lautsprecher abspielen."""
from collections import deque
from pathlib import Path
import threading
import time
import wave

RATE = 16000
FRAME_BYTES = 2  # PCM16, mono
GAP_FRAMES = RATE // 2
SOUND_DIR = Path(__file__).with_name("sounds")
CUE_NAMES = (
    "wake", "curious", "happy", "excited", "confused", "disappointed",
    "worried", "surprised", "sleepy", "stopped", "offering", "picking",
)


class EmoteAudio:
    def __init__(self):
        self._lock = threading.Lock()
        self._device = self._stream = None
        self._sounds = {}
        self._face = None
        self._pending = self._wake = self._cue = b""
        self._speech = deque()
        self._quiet = GAP_FRAMES
        self._after_cue = False
        self._mic_muted_until = 0.0
        self.on_speech = None

    def __enter__(self):
        try:
            import pyaudio

            for name in CUE_NAMES:
                try:
                    with wave.open(str(SOUND_DIR / f"{name}.wav"), "rb") as wav:
                        if (wav.getframerate(), wav.getsampwidth(), wav.getnchannels()) != (RATE, FRAME_BYTES, 1):
                            raise ValueError(f"PCM16 mono bei {RATE} Hz erwartet")
                        self._sounds[name] = wav.readframes(wav.getnframes())
                except (OSError, ValueError, wave.Error) as error:
                    print(f"Roboterton {name} fehlt oder ist nicht lesbar: {error}", flush=True)
            self._device = pyaudio.PyAudio()

            def callback(_input, frames, timing, _status):
                delay = max(0.0, timing["output_buffer_dac_time"] - timing["current_time"])
                return self._render(frames, delay), pyaudio.paContinue

            self._stream = self._device.open(
                format=pyaudio.paInt16, channels=1, rate=RATE, output=True,
                frames_per_buffer=320, stream_callback=callback,
            )
        except (ImportError, OSError, ValueError, wave.Error) as error:
            self.__exit__()
            print(f"Tonausgabe nicht verfügbar: {error}", flush=True)
        return self

    def __exit__(self, *_exc):
        if self._stream is not None:
            self._stream.close()
            self._stream = None
        if self._device is not None:
            self._device.terminate()
            self._device = None

    def face(self, clip, *, preview=False):
        with self._lock:
            if clip != self._face:
                self._face = clip
                name = "wake" if preview and clip == "listening" else clip
                self._pending = self._sounds.get(name, b"")

    def wake(self, clip):
        with self._lock:
            self._face = clip
            self._pending = b""
            self._wake = self._sounds.get("surprised" if clip == "surprised" else "wake", b"")

    def speech(self, pcm, *, status=False):
        if pcm and self._stream is not None:
            with self._lock:
                self._speech.append((memoryview(pcm), status))

    def interrupt(self):
        with self._lock:
            self._speech = deque((pcm, status) for pcm, status in self._speech if status)

    def filter_mic(self, pcm, capture_start):
        with self._lock:
            return bytes(len(pcm)) if capture_start < self._mic_muted_until else pcm

    def _read_speech(self, size):
        block = bytearray()
        while self._speech and len(block) < size:
            pcm, status = self._speech.popleft()
            available = size - len(block)
            block.extend(pcm[:available])
            if len(pcm) > available:
                self._speech.appendleft((pcm[available:], status))
        return block

    def _render(self, frames, delay):
        size = frames * FRAME_BYTES
        with self._lock:
            ready = self._quiet >= GAP_FRAMES
            if not self._cue and ready:
                if self._wake:
                    self._cue, self._wake = self._wake, b""
                elif not self._speech and self._pending:
                    self._cue, self._pending = self._pending, b""

            if self._cue:
                pcm, self._cue = self._cue[:size], self._cue[size:]
                self._after_cue = True
                # Deckt kurze Nachhallzeit und den tatsächlichen Geräte-Puffer ab.
                self._mic_muted_until = time.monotonic() + delay + len(pcm) / (RATE * FRAME_BYTES) + 0.08
            elif self._speech and not self._wake and (ready or not self._after_cue):
                pcm = self._read_speech(size)
                self._after_cue = False
                if self.on_speech:
                    self.on_speech(len(pcm) / (RATE * FRAME_BYTES))
            else:
                pcm = b""

            quiet = frames - len(pcm) // FRAME_BYTES
            self._quiet = min(GAP_FRAMES, quiet if pcm else self._quiet + quiet)
        return bytes(pcm).ljust(size, b"\0")
