# The engine is dependency-free C++17. This file lets the same folder be used
# as an ESP-IDF component (firmware/ pulls it in through EXTRA_COMPONENT_DIRS)
# or built as a plain static library anywhere else. The tools in tools/ don't
# need it: they compile core/src/*.cpp straight in (see their headers).
#
# No -ffast-math, here or in the tools: it keeps float maths as close as it can
# be between the board and a PC, so the tools' renders show the pixels the
# device draws.
# Adding a .cpp to src/ means adding it to both lists below.
if(ESP_PLATFORM)
    idf_component_register(
        SRCS "src/pet.cpp" "src/pet_raster.cpp" "src/pet_presets.cpp" "src/pet_audio.cpp"
        INCLUDE_DIRS "include"
        PRIV_INCLUDE_DIRS "src")
    # -mtext-section-literals puts each function's constants next to its code. The engine is big
    # enough that, kept in one pool, the far ones end up out of reach of the instructions loading them.
    target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -mtext-section-literals)
    # The table of faces goes in PSRAM, out of the way of the fast internal RAM (see PET_BIG_TABLE
    # in pet.cpp). Only when the board's config lets static data live there.
    if(CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PET_BIG_TABLE_PSRAM=1)
    endif()
else()
    cmake_minimum_required(VERSION 3.16)
    project(petcore CXX)
    add_library(petcore STATIC src/pet.cpp src/pet_raster.cpp src/pet_presets.cpp src/pet_audio.cpp)
    target_include_directories(petcore PUBLIC include PRIVATE src)
    target_compile_features(petcore PUBLIC cxx_std_17)
endif()
