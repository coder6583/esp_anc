# audio_clip.c is added in stage 3, when the audio loop plays the song.
# MINIMAL_BUILD is on, so every component used has to be listed in REQUIRES.
# esp_psram must be listed: without it the CONFIG_SPIRAM options in
# sdkconfig.defaults are silently dropped and the PSRAM record buffer fails.
idf_component_register(SRCS "main.c" "adau1372.c" "audio.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_i2s esp_psram)
