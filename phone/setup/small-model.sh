#!/data/data/com.termux/files/usr/bin/sh
# Optional, on the phone: fetch Gemma 3 270M (instruction-tuned, Q8_0 GGUF, 292 MB, SHA-256 checked) into ~/models,
# for ~/llm_server.sh. Gemma is under Google's Gemma terms of use. Needs llama.cpp built by setup/llama-cpp.sh.
set -e
mkdir -p ~/models && cd ~/models
F=gemma3-270m-q8.gguf
if [ ! -f $F ]; then
  curl -fL -o $F.part https://huggingface.co/unsloth/gemma-3-270m-it-GGUF/resolve/main/gemma-3-270m-it-Q8_0.gguf
  mv $F.part $F
fi
echo "d156a5159f2f79c1b1d53c7c1cc20f1ff28ab8d00f17a292620aad13399b9698  $F" | sha256sum -c -
echo "ready:  sh ~/llm_server.sh     (serves it on 127.0.0.1:8092)"
