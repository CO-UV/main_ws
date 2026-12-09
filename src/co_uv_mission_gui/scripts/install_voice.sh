#!/usr/bin/env bash
# Install the mission voice: piper and one Korean model, into a private
# directory.
#
# Not `pip install --user`: piper depends on numpy 2 and onnxruntime, and a
# numpy 2 in site-packages shadows the numpy 1 that this machine's rclpy, VTK
# and cv_bridge extension modules are built against - importing them then fails
# with "_ARRAY_API not found". `--target` keeps the whole dependency set out of
# every interpreter except the voice worker, which puts it on PYTHONPATH itself.
set -euo pipefail

HOME_DIR="${CO_UV_VOICE_HOME:-$HOME/.local/share/co-uv-voice}"
VOICE="${CO_UV_VOICE_NAME:-ko_KR-kss-medium}"

mkdir -p "$HOME_DIR/lib" "$HOME_DIR/voices"
python3 -m pip install --upgrade --target "$HOME_DIR/lib" piper-tts
(cd "$HOME_DIR/voices" && PYTHONPATH="$HOME_DIR/lib" python3 -m piper.download_voices "$VOICE")

echo
echo "voice installed: $HOME_DIR/voices/$VOICE.onnx"
echo "audio player   : $(command -v paplay || command -v pw-play || command -v aplay || echo 'NONE - install pulseaudio-utils or alsa-utils')"
