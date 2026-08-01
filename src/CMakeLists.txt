# Sources are listed explicitly: a GLOB is only evaluated when cmake configures, so newly
# added files are silently left out of the build until something forces a reconfigure.
idf_component_register(
    SRCS "main.c" "fader.c" "al.c"
    INCLUDE_DIRS "."
    REQUIRES esp_adc esp_driver_ledc esp_driver_gpio esp_timer
)
