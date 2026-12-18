#!/bin/sh
# Mac: fetch the driver model (OmniVLA-edge: code pinned to one commit, weights sha256-checked) and build the
# Python environment in host/omnivla/.venv. Safe to run again; it skips what is already there.
set -e
cd "$(dirname "$0")"

CODE=5182600cb4a9ee07684e17cdd2a6cbafc56b8a68       # github.com/NHirose/OmniVLA, 2026-03-24 (MIT licence)
WEIGHTS=b1361b7e24f101edea795a98b00a826b61a97394    # huggingface.co/NHirose/omnivla-edge
SHA=f93b056f124380899fce3e087a5c2b41ce4d8c07e211daad52b6ebf02e80d04d

mkdir -p third_party models
if [ ! -d third_party/OmniVLA ]; then
  git clone -q https://github.com/NHirose/OmniVLA.git third_party/OmniVLA
  git -C third_party/OmniVLA checkout -q $CODE
  # The model asks tensors for a CUDA device number, which does not exist on a Mac: use the tensor's own device.
  sed -i '' -e 's/no_goal_mask.get_device()/no_goal_mask.device/' -e 's/obs_img.get_device()/obs_img.device/' \
      third_party/OmniVLA/inference/model_omnivla_edge.py
fi
[ -f models/omnivla-edge.pth ] || curl -fL --progress-bar -o models/omnivla-edge.pth \
    https://huggingface.co/NHirose/omnivla-edge/resolve/$WEIGHTS/omnivla-edge.pth
echo "$SHA  models/omnivla-edge.pth" | shasum -a 256 -c -

[ -d .venv ] || uv venv -q --seed -p 3.12 .venv
uv pip install -q -p .venv/bin/python torch torchvision efficientnet_pytorch av pillow numpy "setuptools<81" \
    "clip @ https://github.com/openai/CLIP/archive/d05afc436d78f1c48dc0dbf8e5980a9d471f35f6.tar.gz"
echo "driver model ready"
