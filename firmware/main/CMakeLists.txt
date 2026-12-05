idf_component_register(
    SRCS "main.c" "board.c" "senses.c" "audio.c" "store.c" "look.c" "wallclock.c" "orient.c" "power.c" "wifi_time.c" "voice.c" "charge.c" "console.c"
    INCLUDE_DIRS "."
    REQUIRES core esp_lcd esp_driver_gpio esp_driver_spi esp_driver_i2c esp_driver_i2s esp_driver_tsens esp_driver_ledc esp_driver_usb_serial_jtag esp_timer esp_pm
             esp_wifi esp_netif esp_event esp_http_server lwip
             nvs_flash espressif__esp-sr)

# Two build options, passed as -D flags to idf.py (use a separate build folder for each, as
# flash_device.sh does with build-noaudio).
#
# HEX_CLASSIC_BOOT=1: the classic first-boot animation instead of the default one (see
# pet_set_boot_style in core/include/pet.h).
# HEX_NO_AUDIO=1 (scripts/flash_device.sh --no-audio): no speaker, no sounds, no triple-press
# mute. The mics still listen, so he still turns to sounds and dances to music.
if(HEX_CLASSIC_BOOT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HEX_CLASSIC_BOOT=1)
endif()
if(HEX_NO_AUDIO)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HEX_NO_AUDIO=1)
endif()
