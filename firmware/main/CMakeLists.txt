idf_component_register(
    SRCS "main.c" "board.c" "senses.c" "audio.c" "store.c" "look.c" "wallclock.c" "link.c" "orient.c" "power.c" "wifi_time.c" "voice.c" "charge.c" "radio.c" "pack.c"
    INCLUDE_DIRS "."
    REQUIRES core esp_lcd esp_driver_gpio esp_driver_spi esp_driver_i2c esp_driver_i2s esp_driver_tsens esp_driver_ledc esp_driver_usb_serial_jtag esp_timer esp_pm
             esp_wifi esp_netif esp_event esp_http_server esp_http_client lwip
             nvs_flash bt espressif__esp-sr esp_partition)

# A no-audio build (scripts/flash_device.sh --no-audio): no speaker, no sounds, no
# triple-press mute. The mics still listen (turning to sounds, dancing).
if(HEX_CLASSIC_BOOT)  # (scripts/flash_device.sh --personal: the classic first boot, see pet_set_boot_style)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HEX_CLASSIC_BOOT=1)
endif()
if(HEX_NO_AUDIO)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HEX_NO_AUDIO=1)
endif()
