#!/bin/zsh
# Builds the customiser's engine (src/engine/hex.js + hex.wasm). It should be the same engine as the firmware on
# the board, so the preview behaves like him: by default this repo's core/ (what the firmware builds from);
# HEX_CORE=path/to/core for another.
# Needs Emscripten: source ~/emsdk/emsdk_env.sh first (or this does it if it's in ~/emsdk).
set -e
HERE=${0:A:h}
CORE=${HEX_CORE:-$HERE/../../core}
command -v em++ >/dev/null || source ~/emsdk/emsdk_env.sh >/dev/null
OUT=$HERE/../src/engine
mkdir -p $OUT
FN=(hex_init hex_tick hex_time hex_look hex_touch hex_shake hex_expr hex_show_time hex_presence hex_param hex_param_get
    hex_stage hex_commit hex_roll hex_debug
    hex_param_count hex_param_info hex_values hex_values_apply hex_preset_count hex_preset_name hex_preset_apply
    hex_memory_due hex_memory_save hex_memory_len hex_memory_buf hex_memory_load hex_play_boot hex_play_wakeup hex_play_poweron
    hex_audio hex_mute hex_event hex_poke hex_carried hex_roll_peek hex_roll_values hex_resize hex_preset_values hex_expr_count hex_expr_name hex_custom_load hex_custom_play hex_custom_play_from hex_custom_seek hex_custom_stop hex_custom_playing hex_custom_hold hex_custom_trigger hex_story_count hex_story_name hex_story_keys hex_face_total hex_face_name hex_face_pose malloc free)
em++ -O3 -std=c++17 -include cstdlib -include cstdio -include cstring -include cmath -I$CORE/include \
  $HERE/hex_engine.cpp $CORE/src/*.cpp \
  -sMODULARIZE=1 -sEXPORT_ES6=1 -sEXPORT_NAME=HexEngine -sENVIRONMENT=web \
  -sALLOW_MEMORY_GROWTH=1 -sFILESYSTEM=0 \
  -sEXPORTED_FUNCTIONS=${(j:,:)${FN/#/_}} \
  -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAP16,HEAPF32,stringToUTF8,lengthBytesUTF8,UTF8ToString \
  -o $OUT/hex.js
ls -la $OUT
