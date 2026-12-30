#!/usr/bin/env bash
# Builds the real sketch with the real LovyanGFX drawing code against mocked Arduino/ESP32 libraries, connects it to a
# simulated ELM327 (K-line) and checks the PIN flow, fault codes, settings, language and sleep. Also renders every screen.
# Needs: g++ (C++17), gcc, git (first run), python3.
set -euo pipefail
cd "$(dirname "$0")"
L=.lovyangfx; O=.obj; mkdir -p $O shots
[ -d $L/src ] || git -c advice.detachedHead=false clone -q --depth 1 --branch 1.3.2 https://github.com/lovyan03/LovyanGFX $L
F="-w -std=gnu++17 -DLGFX_LINUX_FB -ffunction-sections -fdata-sections -I $L/src"
if [ ! -f $O/done ]; then
  for f in LGFXBase lgfx_fonts lgfx_v1 lgfx_v1_panel lgfx_v1_platforms; do g++ -O1 $F -c $L/src/lgfx/v1/$f.cpp -o $O/$f.o; done
  for f in $L/src/lgfx/utility/*.c; do gcc -w -O1 -c "$f" -o $O/$(basename "$f" .c).o; done
  touch $O/done
fi
python3 gen.py ../HondaOBD_CYD/HondaOBD_CYD.ino
g++ -I stubs $F -g -O1 -fsanitize=address,undefined -DTFT_PANEL=2 -I ../HondaOBD_CYD host.cpp $O/*.o -Wl,--gc-sections -lpthread -o test_host
./test_host
NL=1 ./test_host
g++ -I stubs $F -g -O1 -fsanitize=address,undefined -DCONFIG_IDF_TARGET_ESP32S3 -I ../HondaOBD_CYD host_s3.cpp $O/*.o -Wl,--gc-sections -lpthread -o test_s3
./test_s3
NL=1 ./test_s3
