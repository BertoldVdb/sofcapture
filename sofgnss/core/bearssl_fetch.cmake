# Fetch BearSSL 0.6 for compact bare-metal RSA-3072 public exponentiation (i31).
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()
if(POLICY CMP0169)
  cmake_policy(SET CMP0169 OLD)
endif()
include(FetchContent)
FetchContent_Declare(bearssl
    URL https://www.bearssl.org/bearssl-0.6.tar.gz
    URL_HASH SHA256=6705bba1714961b41a728dfc5debbe348d2966c117649392f8c8139efc83ff14)
FetchContent_GetProperties(bearssl)
if(NOT bearssl_POPULATED)
  FetchContent_Populate(bearssl)
endif()

set(BEARSSL_RSA_I31_SOURCES
    ${bearssl_SOURCE_DIR}/src/rsa/rsa_i31_pub.c
    ${bearssl_SOURCE_DIR}/src/int/i31_add.c
    ${bearssl_SOURCE_DIR}/src/int/i31_bitlen.c
    ${bearssl_SOURCE_DIR}/src/int/i31_decode.c
    ${bearssl_SOURCE_DIR}/src/int/i31_decmod.c
    ${bearssl_SOURCE_DIR}/src/int/i31_encode.c
    ${bearssl_SOURCE_DIR}/src/int/i31_fmont.c
    ${bearssl_SOURCE_DIR}/src/int/i31_iszero.c
    ${bearssl_SOURCE_DIR}/src/int/i31_modpow2.c
    ${bearssl_SOURCE_DIR}/src/int/i31_montmul.c
    ${bearssl_SOURCE_DIR}/src/int/i31_muladd.c
    ${bearssl_SOURCE_DIR}/src/int/i31_ninv31.c
    ${bearssl_SOURCE_DIR}/src/int/i31_sub.c
    ${bearssl_SOURCE_DIR}/src/int/i31_tmont.c
    ${bearssl_SOURCE_DIR}/src/int/i32_div32.c
    ${bearssl_SOURCE_DIR}/src/codec/ccopy.c
)
set(BEARSSL_INCLUDE_DIRS
    ${bearssl_SOURCE_DIR}/inc
    ${bearssl_SOURCE_DIR}/src
)
