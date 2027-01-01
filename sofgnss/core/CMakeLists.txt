idf_component_register(
    SRCS
        src/frame_parser.cpp
        src/msg_queue.cpp
        src/pvdb.cpp
        src/timing_reporter.cpp
        src/sof_spin_source.cpp
        src/ota_receiver.cpp
        src/cal_signal.cpp
        src/mldsa65_verify.c
    INCLUDE_DIRS include
    PRIV_REQUIRES heap
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(${CMAKE_CURRENT_LIST_DIR}/mldsa_fetch.cmake)
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/src"
        "${mldsa_native_SOURCE_DIR}/mldsa")
endif()
