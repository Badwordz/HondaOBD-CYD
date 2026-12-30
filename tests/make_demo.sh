#!/usr/bin/env bash
# Makes docs/assets/demo.gif. Run run_tests.sh first. Needs python3 with pillow and numpy, and ffmpeg.
set -euo pipefail
cd "$(dirname "$0")"; mkdir -p gif; rm -f gif/*
g++ -I stubs -w -std=gnu++17 -DLGFX_LINUX_FB -ffunction-sections -fdata-sections -I .lovyangfx/src -O2 -DCONFIG_IDF_TARGET_ESP32S3 -I ../HondaOBD_CYD host_gif.cpp .obj/*.o -Wl,--gc-sections -lpthread -o test_gif
./test_gif; python3 demo_scene.py
ffmpeg -v error -y -framerate 20 -i gif/s%04d.png -vf "split[a][b];[a]palettegen=max_colors=192:stats_mode=full[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" ../docs/assets/demo.gif
