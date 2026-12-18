#!/bin/sh
# Laptop setup, run once from this folder:  sh setup.sh
# Makes .venv (Python 3.12) with the packages in requirements.txt, fetches the voice (Kokoro v1.0, Apache 2.0,
# SHA-256 checked) into models/, and pulls the talking mind (Dolphin 3, 8B) into Ollama.
# Needs: uv (https://docs.astral.sh/uv/) and Ollama (https://ollama.com). The other models (Qwen3-VL, Depth
# Anything V2, Whisper) download themselves from Hugging Face on the first run of pet.py.
set -e
cd "$(dirname "$0")"
[ -d .venv ] || uv venv -p 3.12 .venv
uv pip install -q -p .venv/bin/python -r requirements.txt
R=https://github.com/thewh1teagle/kokoro-onnx/releases/download/model-files-v1.1
mkdir -p models memory
get() {  # file sha256
  [ -f "models/$1" ] || curl -fL --progress-bar -o "models/$1" "$R/$1"
  echo "$2  models/$1" | shasum -a 256 -c -
}
get kokoro-v1.0.onnx beb0d1848dee9a49da392cc3df26958d46cfa35d321edf434f52949153f0df3a
get voices-v1.0.bin bca610b8308e8d99f32e6fe4197e7ec01679264efed0cac9140fe9c29f1fbf7d
if command -v ollama > /dev/null; then ollama pull dolphin3:8b; else echo "Ollama not found: install it, then: ollama pull dolphin3:8b"; fi
echo "laptop side ready:  .venv/bin/python pet.py --calm"
