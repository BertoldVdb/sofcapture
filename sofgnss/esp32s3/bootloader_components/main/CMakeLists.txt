idf_component_register(
    SRCS "bootloader_start.c"
    REQUIRES bootloader bootloader_support spi_flash
)

idf_build_get_property(scripts BOOTLOADER_LINKER_SCRIPT)
target_linker_script(${COMPONENT_LIB} INTERFACE "${scripts}")

target_link_libraries(${COMPONENT_LIB} INTERFACE "-u bootloader_hooks_include")

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    set(digest_h "${CMAKE_CURRENT_BINARY_DIR}/trusted_rsa_digest.h")
    if(NOT SECURE_BOOT_SIGNING_KEY)
        get_filename_component(rsa_key "${CONFIG_SECURE_BOOT_SIGNING_KEY}"
            ABSOLUTE BASE_DIR "${PROJECT_SOURCE_DIR}")
    else()
        set(rsa_key "${SECURE_BOOT_SIGNING_KEY}")
    endif()
    add_custom_command(
        OUTPUT "${digest_h}"
        COMMAND python3 "${CMAKE_CURRENT_LIST_DIR}/gen_rsa_digest.py"
                "${rsa_key}" "${digest_h}" ${ESPSECUREPY}
        DEPENDS "${rsa_key}" "${CMAKE_CURRENT_LIST_DIR}/gen_rsa_digest.py"
        COMMENT "Generating trusted_rsa_digest.h for 2nd-stage bootloader"
    )
    add_custom_target(bootloader_rsa_digest_hdr DEPENDS "${digest_h}")
    add_dependencies(${COMPONENT_LIB} bootloader_rsa_digest_hdr)
    target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
endif()
