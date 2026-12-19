idf_component_register(
    SRCS
        "main.c"
        "mavlink/mavlink_interface.c"
    INCLUDE_DIRS
        "."
        "mavlink"
    REQUIRES
        mavlink
        esp_driver_uart
        esp_driver_gpio
    PRIV_REQUIRES
        esp_timer
        esp_wifi
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-error=address-of-packed-member
)

# The MAVLink component exports its own folder; its headers are under c_library_v2
# (#include "common/mavlink.h").
idf_component_get_property(mavlink_dir espressif__mavlink COMPONENT_DIR)
target_include_directories(${COMPONENT_LIB} PRIVATE "${mavlink_dir}/c_library_v2")
