"""Standalone piper speaker: loads the voice once, then speaks stdin lines.

Runs as its own process, and imports nothing from this package, because piper
brings numpy 2 and onnxruntime with it. Those must not shadow the numpy the
rclpy and VTK extension modules in the GUI process were built against, so the
piper install lives in a private directory that only this process puts on its
path (see `speech.piper_environment`). Loading the model takes a second or two
and synthesis blocks; keeping both out here leaves the Qt event loop free.

Protocol: one UTF-8 line of text per phrase on stdin, spoken in order. A blank
line is ignored, EOF ends the process. Status goes to stderr, never stdout.
"""
import argparse
import os
import subprocess
import sys
import tempfile
import wave

# Whatever the desktop actually runs, in the order worth trying. paplay and
# pw-play read the WAV header; aplay is the ALSA fallback.
PLAYERS = ("paplay", "pw-play", "aplay")


def find_player():
    from shutil import which

    for name in PLAYERS:
        path = which(name)
        if path:
            return path
    return None


def play(player, wav_path):
    subprocess.run([player, wav_path], check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def speak(voice, player, text, directory):
    path = os.path.join(directory, "phrase.wav")
    with wave.open(path, "wb") as stream:
        voice.synthesize_wav(text, stream)
    play(player, path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="piper .onnx voice")
    args = parser.parse_args(argv)

    player = find_player()
    if player is None:
        print(f"no audio player found (tried {', '.join(PLAYERS)})",
              file=sys.stderr, flush=True)
        return 2

    from piper import PiperVoice

    voice = PiperVoice.load(args.model)
    print("ready", file=sys.stderr, flush=True)

    with tempfile.TemporaryDirectory(prefix="co-uv-voice-") as directory:
        for line in sys.stdin:
            text = line.strip()
            if not text:
                continue
            try:
                speak(voice, player, text, directory)
            except Exception as error:  # one bad phrase must not end narration
                print(f"speak failed: {error}", file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
