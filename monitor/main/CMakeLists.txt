idf_component_register(
    SRCS "waveshare_rgb_lcd_port.c" "main.c" "lvgl_port.c" "waveshare_twai_port.c" "lv_font_dseg7_64.c"
    INCLUDE_DIRS "."
                       REQUIRES nvs_flash espressif__esp_lcd_touch espressif__esp_lcd_touch_gt911 esp_driver_usb_serial_jtag
                       )

# OBD_POLL=1: TWAI normal mode + active OBD requests (required for EOT 221154).
# Comment out for passive listen-only bus monitoring.
target_compile_definitions(${COMPONENT_LIB} PRIVATE OBD_POLL=1)

# Bench demo sweep: build with `FAKE_DASH=1 idf.py build`. Default = real CAN.
if(DEFINED ENV{FAKE_DASH})
  target_compile_definitions(${COMPONENT_LIB} PRIVATE FAKE_TEMP=1)
endif()

idf_component_get_property(lvgl_lib lvgl__lvgl COMPONENT_LIB)
target_compile_options(${lvgl_lib} PRIVATE -Wno-format)
