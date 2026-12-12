"""Unit tests for the harvest sound effects (no audio device needed)."""

import wave

from greenhouse_behavior.harvest_sound import (
    RATE,
    SOUNDS,
    PaplayPlayer,
    SilentPlayer,
    make_player,
    tone,
)


class Logger:
    def __init__(self):
        self.messages = []

    def info(self, text):
        self.messages.append(text)

    def warning(self, text):
        self.messages.append(text)


def test_tone_length_and_range():
    samples = tone(500.0, 1100.0, 0.1)
    assert len(samples) == int(RATE * 0.1)
    assert max(abs(s) for s in samples) <= 1.0


def test_player_writes_valid_wav_files(tmp_path):
    player = PaplayPlayer(folder=tmp_path)
    assert set(player.files) == set(SOUNDS)
    with wave.open(str(player.files["pop"])) as f:
        assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, RATE)
        assert f.getnframes() > 0


def test_sound_off_gives_silent_player():
    assert isinstance(make_player(False, Logger()), SilentPlayer)
