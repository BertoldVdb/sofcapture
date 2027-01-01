# Build the host-side ML-DSA-65 signing/key utility (mldsa65_tool) using the
# host C compiler, independent of any cross-compilation toolchain.
# Requires mldsa_native_SOURCE_DIR (from core/mldsa_fetch.cmake).
set(MLDSA65_TOOL "${CMAKE_BINARY_DIR}/mldsa65_tool")
if(NOT TARGET mldsa65_tool_bin)
  find_program(SOFGNSS_HOST_CC NAMES cc gcc clang REQUIRED)
  set(_mldsa65_tool_src "${CMAKE_CURRENT_LIST_DIR}/mldsa65_tool.c")

  add_custom_command(
      OUTPUT "${MLDSA65_TOOL}"
      COMMAND "${SOFGNSS_HOST_CC}" -O2 -Wall -Wextra
              "-I${mldsa_native_SOURCE_DIR}/mldsa"
              "${_mldsa65_tool_src}" -o "${MLDSA65_TOOL}"
      DEPENDS "${_mldsa65_tool_src}" "${mldsa_native_SOURCE_DIR}/mldsa/mldsa_native.c"
      COMMENT "Building host mldsa65_tool"
  )
  add_custom_target(mldsa65_tool_bin DEPENDS "${MLDSA65_TOOL}")
endif()
