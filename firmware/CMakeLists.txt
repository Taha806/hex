# Hex (the DeskPet project) firmware for the Waveshare ESP32-S3-Touch-AMOLED-1.75.
# The eye engine is the shared ../core folder, the same code the Mac studio runs.
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../core")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# A profiling build (-DHEX_PROFILE=1): the log also says where each frame's cycles go
if(HEX_PROFILE)
    idf_build_set_property(COMPILE_DEFINITIONS "PET_PROFILE=1" APPEND)
endif()
# With it, -DHEX_BENCH=1: he's handed a new expression every few seconds, so the log's per-case
# frame times (idle, a blink, an expression change) can be compared build to build
if(HEX_BENCH)
    idf_build_set_property(COMPILE_DEFINITIONS "PET_BENCH=1" APPEND)
endif()
project(deskpet)
