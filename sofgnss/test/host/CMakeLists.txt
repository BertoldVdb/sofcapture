# Host build of the portable core plus its tests.
#   cmake -S test/host -B test/host/build && cmake --build test/host/build && test/host/build/sofgnss_tests
cmake_minimum_required(VERSION 3.16)
project(sofgnss_tests C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
set(STM32 ${CMAKE_CURRENT_SOURCE_DIR}/../../stm32g4)
set(ESP32 ${CMAKE_CURRENT_SOURCE_DIR}/../../esp32s3)

include(${CORE}/mldsa_fetch.cmake)
include(${CORE}/bearssl_fetch.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mldsa65_host_tool.cmake)

set(TEST_CRYPTO_VECTORS_H ${CMAKE_CURRENT_BINARY_DIR}/test_crypto_vectors.h)
add_custom_command(
    OUTPUT ${TEST_CRYPTO_VECTORS_H}
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/gen_crypto_vectors.py ${MLDSA65_TOOL} ${TEST_CRYPTO_VECTORS_H}
    DEPENDS ${MLDSA65_TOOL} ${CMAKE_CURRENT_SOURCE_DIR}/gen_crypto_vectors.py
    COMMENT "Generating RSA-3072 + ML-DSA-65 host test vectors"
)

add_executable(sofgnss_tests
    ${CORE}/src/frame_parser.cpp
    ${CORE}/src/msg_queue.cpp
    ${CORE}/src/pvdb.cpp
    ${CORE}/src/timing_reporter.cpp
    ${CORE}/src/sof_spin_source.cpp
    ${CORE}/src/ota_receiver.cpp
    ${CORE}/src/cal_signal.cpp
    ${CORE}/src/mldsa65_verify.c
    ${CORE}/src/rsa3072_pss.c
    ${BEARSSL_RSA_I31_SOURCES}
    ${STM32}/boot/sha256.c
    hal_sim.cpp
    test_main.cpp
    test_frame_parser.cpp
    test_msg_queue.cpp
    test_unwrap.cpp
    test_pvdb.cpp
    test_timing_reporter.cpp
    test_sof_spin.cpp
    test_ota_receiver.cpp
    test_sof_schedule.cpp
    test_cal_signal.cpp
    test_pps_filter.cpp
    test_crypto.cpp
    ${TEST_CRYPTO_VECTORS_H}
)
target_include_directories(sofgnss_tests PRIVATE
    ${CORE}/include
    ${CORE}/src
    ${STM32}/boot
    ${mldsa_native_SOURCE_DIR}/mldsa
    ${BEARSSL_INCLUDE_DIRS}
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_options(sofgnss_tests PRIVATE -Wall -Wextra -g)

if(EXISTS "${STM32}/build/sofgnss-signed.bin" AND EXISTS "${STM32}/build/boot_rsa_key.h" AND EXISTS "${STM32}/build/boot_mldsa_key.h")
  target_compile_definitions(sofgnss_tests PRIVATE
      HAVE_REAL_STM32_BUILD=1
      STM32_SIGNED_BIN_PATH="${STM32}/build/sofgnss-signed.bin")
endif()
if(EXISTS "${ESP32}/build/sofgnss.bin" AND EXISTS "${ESP32}/build/esp-idf/port_esp32s3/esp32_mldsa_key.h")
  target_compile_definitions(sofgnss_tests PRIVATE
      HAVE_REAL_ESP32_BUILD=1
      ESP32_SIGNED_BIN_PATH="${ESP32}/build/sofgnss.bin")
endif()

enable_testing()
add_test(NAME core COMMAND sofgnss_tests)
