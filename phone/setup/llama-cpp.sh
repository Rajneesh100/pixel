#!/data/data/com.termux/files/usr/bin/bash
# Optional: builds llama.cpp in Termux so small models (e.g. Gemma 3 270M, ~1 s replies) run on the phone itself.
# Progress is logged to /sdcard/Download/termux-setup.log
LOG=/sdcard/Download/termux-setup.log
exec > >(tee "$LOG") 2>&1
set -e
export DEBIAN_FRONTEND=noninteractive

termux-wake-lock
# Pin the official mirror and use apt directly; pkg otherwise rotates through mirrors that may be mid-sync.
[ -e "$PREFIX/etc/termux/chosen_mirrors" ] || ln -s "$PREFIX/etc/termux/mirrors/default" "$PREFIX/etc/termux/chosen_mirrors"
echo "deb https://packages-cf.termux.dev/apt/termux-main stable main" > "$PREFIX/etc/apt/sources.list"
APT_OPTS="-y -o Dpkg::Options::=--force-confnew"
apt-get update
apt-get $APT_OPTS upgrade
apt-get $APT_OPTS install python python-pip git clang cmake make

python --version
echo PYTHON_DONE

cd ~
[ -d llama.cpp ] || git clone --depth 1 https://github.com/ggml-org/llama.cpp
cd llama.cpp
cmake -B build -DCMAKE_BUILD_TYPE=Release -DLLAMA_CURL=OFF
cmake --build build --config Release -j 4 --target llama-cli llama-server
ls -la build/bin
echo SETUP_DONE
termux-wake-unlock
