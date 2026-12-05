# Hex firmware for the Waveshare ESP32-S3-Touch-AMOLED-1.75 (ESP-IDF 5.5). Build and flash with
# scripts/flash_device.sh, or `idf.py build flash monitor` from this folder.
# The engine is the portable ../core folder, pulled in as an extra component: the same code the
# test programs in ../tools link, so a change there shows up in both.
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../core")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# A profiling build (idf.py -DHEX_PROFILE=1 build): the log also says where each frame's time goes
if(HEX_PROFILE)
    idf_build_set_property(COMPILE_DEFINITIONS "PET_PROFILE=1" APPEND)
endif()
project(deskpet)
