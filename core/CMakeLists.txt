# The engine is dependency-free C++17. This file lets the same folder be used
# as an ESP-IDF component (firmware/ pulls it in via EXTRA_COMPONENT_DIRS) or
# built as a plain static library anywhere else.
#
# No -ffast-math: keep float behavior close to the Mac build so the device
# draws the same pixels the studio previews.
if(ESP_PLATFORM)
    idf_component_register(
        SRCS "src/pet.cpp" "src/pet_raster.cpp" "src/pet_presets.cpp" "src/pet_audio.cpp" "src/pet_custom.cpp"
        INCLUDE_DIRS "include"
        PRIV_INCLUDE_DIRS "src")
    # (-mtext-section-literals: the engine's big; its constants kept by their code, or the far ones can't be reached)
    target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -mtext-section-literals)
    # the table of faces goes in PSRAM, out of the way of the fast internal RAM (see PET_BIG_TABLE)
    if(CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PET_BIG_TABLE_PSRAM=1)
    endif()
else()
    cmake_minimum_required(VERSION 3.16)
    project(petcore CXX)
    add_library(petcore STATIC src/pet.cpp src/pet_raster.cpp src/pet_presets.cpp src/pet_audio.cpp src/pet_custom.cpp)
    target_include_directories(petcore PUBLIC include PRIVATE src)
    target_compile_features(petcore PUBLIC cxx_std_17)
endif()
