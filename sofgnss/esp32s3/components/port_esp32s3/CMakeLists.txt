idf_component_register(
    SRCS
        src/usb_port.cpp
        src/usb_descriptors.c
        src/timer_port.cpp
        src/uart_port.cpp
        src/sys_port.cpp
        src/ota_port.cpp
        src/cal_port.cpp
    INCLUDE_DIRS include
    REQUIRES core
    PRIV_REQUIRES esp_driver_mcpwm esp_driver_uart esp_driver_gpio esp_timer usb app_update esp_app_format bootloader_support mbedtls esp_driver_spi esp_driver_ledc
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    include("${CMAKE_CURRENT_LIST_DIR}/../../../core/mldsa_fetch.cmake")
    include("${CMAKE_CURRENT_LIST_DIR}/../../../tools/mldsa65_host_tool.cmake")

    get_filename_component(pq_key "${CONFIG_SOFGNSS_PQ_SIGNING_KEY}"
        ABSOLUTE BASE_DIR "${CMAKE_SOURCE_DIR}")
    set(pq_key_h "${CMAKE_CURRENT_BINARY_DIR}/esp32_mldsa_key.h")
    add_custom_command(
        OUTPUT "${pq_key_h}"
        COMMAND "${MLDSA65_TOOL}" pubkey "${pq_key}" "${pq_key_h}" kEsp32MldsaPublicKey
        DEPENDS "${pq_key}" "${MLDSA65_TOOL}"
        COMMENT "Generating esp32_mldsa_key.h"
    )
    add_custom_target(esp32_mldsa_key_hdr DEPENDS "${pq_key_h}")
    add_dependencies(${COMPONENT_LIB} esp32_mldsa_key_hdr)
    target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
endif()

# TinyUSB finds tusb_config.h here.
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/include")

# Only TinyUSB calls these, so force the linker to keep them.
target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-u tud_descriptor_device_cb -u tud_descriptor_configuration_cb -u tud_descriptor_string_cb")
