cmake_minimum_required(VERSION 3.16)

# The portable core, shared with the STM32 port.
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../core)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sofgnss)

# Append the ML-DSA-65 post-quantum signature trailer after ESP-IDF signs
# sofgnss.bin with RSA-3072 (Secure Boot V2).
if(CONFIG_SECURE_BOOT_BUILD_SIGNED_BINARIES)
    include(${CMAKE_CURRENT_LIST_DIR}/../core/mldsa_fetch.cmake)
    include(${CMAKE_CURRENT_LIST_DIR}/../tools/mldsa65_host_tool.cmake)
    get_filename_component(pq_signing_key "${CONFIG_SOFGNSS_PQ_SIGNING_KEY}"
        ABSOLUTE BASE_DIR "${CMAKE_CURRENT_LIST_DIR}")
    set(pq_timestamp "${CMAKE_BINARY_DIR}/.pq_signed_bin_timestamp")
    add_custom_command(
        OUTPUT "${pq_timestamp}"
        COMMAND python3 "${CMAKE_CURRENT_LIST_DIR}/sign_pq.py" sign
                "${pq_signing_key}" "${MLDSA65_TOOL}" "${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin"
        COMMAND ${CMAKE_COMMAND} -E md5sum "${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin" > "${pq_timestamp}"
        DEPENDS "${CMAKE_BINARY_DIR}/.signed_bin_timestamp"
                "${pq_signing_key}" "${MLDSA65_TOOL}"
                "${CMAKE_CURRENT_LIST_DIR}/sign_pq.py"
        VERBATIM
        COMMENT "Appending ML-DSA-65 signature trailer to ${CMAKE_PROJECT_NAME}.bin"
    )
    add_custom_target(gen_pq_signed_binary ALL DEPENDS "${pq_timestamp}")
    add_dependencies(gen_pq_signed_binary gen_project_binary)
    if(TARGET app)
        add_dependencies(app gen_pq_signed_binary)
    endif()
    if(TARGET merge-bin)
        add_dependencies(merge-bin gen_pq_signed_binary)
    endif()

    set(full_bin "${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}-full.bin")
    add_custom_command(
        OUTPUT "${full_bin}"
        COMMAND ${ESPTOOLPY} merge_bin -o "${full_bin}" "@${CMAKE_BINARY_DIR}/flash_args"
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        DEPENDS "${pq_timestamp}"
                "${CMAKE_BINARY_DIR}/bootloader/bootloader.bin"
                "${CMAKE_BINARY_DIR}/partition_table/partition-table.bin"
                "${CMAKE_BINARY_DIR}/ota_data_initial.bin"
        VERBATIM
        COMMENT "Merging full flash image ${CMAKE_PROJECT_NAME}-full.bin (offset 0x0)"
    )
    add_custom_target(gen_full_binary ALL DEPENDS "${full_bin}")
    add_dependencies(gen_full_binary gen_pq_signed_binary bootloader partition-table blank_ota_data)
endif()
