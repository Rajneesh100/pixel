#!/data/data/com.termux/files/usr/bin/sh
# Optional: a small model served on the phone itself (llama.cpp, built by setup/llama-cpp.sh). body.py sends chat it
# does not understand as an order to port 8092.   sh ~/llm_server.sh [model.gguf] [port]
# Measured on a Snapdragon 435 phone with 2 GB RAM: Gemma 3 270M (Q8, 292 MB) answers in 1.1 to 1.4 s.
M=${1:-$HOME/models/gemma3-270m-q8.gguf}
P=${2:-8092}
cd $HOME/models
setsid nohup $HOME/llama.cpp/build/bin/llama-server -m "$M" --jinja -c 1024 -t 4 --host 127.0.0.1 --port $P \
  > $HOME/models/llm-$P.log 2>&1 < /dev/null &
