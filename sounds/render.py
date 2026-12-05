"""Erzeugt Clankis kurze Robotertöne und eine Hörprobe als PCM-WAV."""

import math
import struct
import wave
from pathlib import Path


RATE = 16000
OUTPUT = Path(__file__).resolve().parent
NOTE_GAP = 0.016
EDGE_SILENCE = 0.010
PREVIEW_GAP = 0.500

# Jede Silbe besteht aus Länge (Sekunden), Startton und Zielton (Hertz).
CUES = {
    "wake": ((0.080, 690, 790), (0.110, 1000, 1150)),
    "curious": ((0.090, 565, 630), (0.130, 740, 1070)),
    "happy": ((0.060, 650, 670), (0.070, 825, 830), (0.120, 970, 1040)),
    "excited": ((0.053, 810, 950), (0.053, 980, 1150), (0.055, 1120, 1300), (0.088, 1420, 1360)),
    "confused": ((0.115, 800, 510), (0.100, 495, 655)),
    "disappointed": ((0.078, 740, 650), (0.150, 580, 385)),
    "worried": ((0.065, 650, 595), (0.065, 660, 575), (0.095, 570, 490)),
    "surprised": ((0.135, 480, 1280), (0.072, 1290, 1120)),
    "sleepy": ((0.125, 530, 420), (0.180, 400, 290)),
    "stopped": ((0.065, 810, 770), (0.085, 460, 420)),
    "offering": ((0.088, 785, 780), (0.142, 1040, 1050)),
    "picking": ((0.075, 680, 435), (0.060, 910, 840)),
}


def silence(seconds):
    return bytes(2 * round(seconds * RATE))


def syllable(duration, start, end, volume):
    count = round(duration * RATE)
    phase = 0.0
    pcm = bytearray()
    for i in range(count):
        time = i / RATE
        progress = i / (count - 1)
        glide = progress * progress * (3 - 2 * progress)
        pitch = start + (end - start) * glide
        vibrato = 1 + 0.009 * math.sin(math.tau * 23 * time)
        phase += math.tau * pitch * vibrato / RATE

        edge = min(1.0, time / 0.009, (duration - time) / 0.023)
        envelope = math.sin(math.pi * edge / 2) ** 2 * (1 - 0.25 * progress)
        modulator = math.sin(phase * 2) * (0.23 + 0.1 * math.sin(math.tau * 12 * time))
        tone = 0.85 * math.sin(phase + modulator) + 0.15 * math.sin(phase * 2)
        pcm.extend(struct.pack("<h", round(32767 * volume * envelope * tone)))
    return bytes(pcm)


def write_wave(name, pcm):
    with wave.open(str(OUTPUT / f"{name}.wav"), "wb") as file:
        file.setparams((1, 2, RATE, 0, "NONE", "not compressed"))
        file.writeframes(pcm)


def main():
    preview = []
    elapsed = 0.0
    for name, notes in CUES.items():
        volume = 0.15 if name == "sleepy" else 0.22
        pcm = silence(EDGE_SILENCE) + silence(NOTE_GAP).join(
            syllable(duration, start, end, volume) for duration, start, end in notes
        ) + silence(EDGE_SILENCE)
        write_wave(name, pcm)
        seconds = len(pcm) / (2 * RATE)
        print(f"{elapsed:6.3f}s  {name:<12} {seconds:.3f}s")
        preview.append(pcm)
        elapsed += seconds + PREVIEW_GAP
    write_wave("preview", silence(PREVIEW_GAP).join(preview))


if __name__ == "__main__":
    main()
