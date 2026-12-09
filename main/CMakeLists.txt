# MINIMAL_BUILD is on, so every component used has to be listed in REQUIRES.
# esp_psram must be listed: without it the CONFIG_SPIRAM options in
# sdkconfig.defaults are silently dropped and the PSRAM record buffers fail.
idf_component_register(SRCS "main.c" "adau1372.c" "audio.c" "audio_clip.c" "anc.c" "uart_comm.c"
                       INCLUDE_DIRS "."
                       LDFRAGMENTS "linker.lf"
                       REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_i2s
                                esp_driver_usb_serial_jtag vfs esp_timer esp_psram)

# The per-sample ANC and audio code runs 48000 times a second; build it with -O2
# even in a debug configuration, as the STM32 project did.
set_source_files_properties(anc.c audio.c PROPERTIES COMPILE_OPTIONS "-O2")
