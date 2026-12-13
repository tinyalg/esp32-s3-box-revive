idf_component_register(
    SRCS "s3box_display.c"
    INCLUDE_DIRS "include"
    REQUIRES driver
    PRIV_REQUIRES esp_lcd
)
