"""Sound effects for the simulated harvest, synthesized here (no audio files in the repo).

    pop     one apple goes into the crate
    chime   a row is done or the crate is full
    unload  the crate is emptied at the delivery point

Played with paplay (PulseAudio). Off by default: enable with the harvest node's play_sound
parameter. In the Docker container PulseAudio is reached over TCP, see README.
Null Object pattern: when sound is off or paplay is missing the node gets a SilentPlayer,
so the harvest code calls play() without checking anything.
"""

import math
import shutil
import struct
import subprocess
import tempfile
import wave
from pathlib import Path

RATE = 22050  # samples per second


def tone(freq_start, freq_end, seconds, volume=0.4):
    """A sine tone gliding from freq_start to freq_end Hz with a soft attack and fade-out."""
    count = int(RATE * seconds)
    samples = []
    phase = 0.0
    for i in range(count):
        progress = i / count
        freq = freq_start + (freq_end - freq_start) * progress
        phase += 2.0 * math.pi * freq / RATE
        attack = min(1.0, i / (0.005 * RATE))
        samples.append(volume * attack * math.exp(-5.0 * progress) * math.sin(phase))
    return samples


def notes(*freqs, seconds=0.11):
    return [s for f in freqs for s in tone(f, f, seconds)]


SOUNDS = {
    "pop": lambda: tone(500.0, 1100.0, 0.12),
    "chime": lambda: notes(1046.5, 1318.5, 1568.0, 2093.0),  # C6 E6 G6 C7, going up
    "unload": lambda: notes(1568.0, 1318.5, 1046.5, 784.0),  # going down
}


def write_wav(path, samples):
    """16-bit mono WAV."""
    with wave.open(str(path), "wb") as f:
        f.setnchannels(1)
        f.setsampwidth(2)
        f.setframerate(RATE)
        clipped = (max(-1.0, min(1.0, s)) for s in samples)
        f.writeframes(b"".join(struct.pack("<h", int(s * 32767)) for s in clipped))


class SilentPlayer:
    def play(self, name):
        pass


class PaplayPlayer:
    def __init__(self, folder=None):
        self.folder = Path(folder or tempfile.mkdtemp(prefix="harvest_sounds_"))
        self.files = {}
        for name, make in SOUNDS.items():
            self.files[name] = self.folder / f"{name}.wav"
            write_wav(self.files[name], make())

    def play(self, name):
        """Start playing and return at once; a failed playback is just silent."""
        try:
            subprocess.Popen(
                ["paplay", str(self.files[name])],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError:
            pass


def make_player(enabled, logger):
    if not enabled:
        return SilentPlayer()
    if shutil.which("paplay") is None:
        logger.warning("play_sound is on but paplay is missing: apt install pulseaudio-utils")
        return SilentPlayer()
    logger.info("Harvest sounds on.")
    return PaplayPlayer()
