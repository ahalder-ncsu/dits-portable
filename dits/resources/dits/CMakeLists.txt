set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    controller.hpp controller_constants.hpp controller_tuning.hpp runtime_profile.hpp ae352_runtime_profile.hpp
    dits.cpp dits_params.yaml dits_motor_params.yaml dits_motor_output.hpp
    research_protocol.hpp serial_controller.cpp portable_compile.cpp identity.hpp.in)
execute_process(COMMAND git rev-parse HEAD
    WORKING_DIRECTORY "${PX4_SOURCE_DIR}"
    OUTPUT_VARIABLE AE352_PX4_HISTORY OUTPUT_STRIP_TRAILING_WHITESPACE)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/controller.hpp" AE352_CONTROLLER_HASH)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/controller_constants.hpp" AE352_CONSTANTS_HASH)
if(NOT AE352_CONTROLLER_HASH STREQUAL "3613c8f8ac57dd6669d86d682e90057486af42b574eef271a524572f9d8f7958"
   OR NOT AE352_CONSTANTS_HASH STREQUAL "de34d90240e2245a527092e4e2964980a2cd2943af1eb87d5b690e99efe2e761")
    message(FATAL_ERROR "DITS accepted controller or constants hash mismatch")
endif()
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/dits.cpp" AE352_WRAPPER_HASH)
set(AE352_MODULE_CONFIG dits_params.yaml)
set(AE352_VARIANT_SOURCES "")
if(CONFIG_DITS_MOTOR_OUTPUT)
    # Motor-output parameters and gating logic exist only in the pilmotors firmware.
    list(APPEND AE352_MODULE_CONFIG dits_motor_params.yaml)
    list(APPEND AE352_VARIANT_SOURCES dits_motor_params.yaml dits_motor_output.hpp)
endif()
foreach(source controller_tuning.hpp runtime_profile.hpp dits_params.yaml research_protocol.hpp serial_controller.cpp portable_compile.cpp identity.hpp.in ${AE352_VARIANT_SOURCES})
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${source}" hash)
    string(APPEND AE352_PROTOCOL_HASHES "|${hash}")
endforeach()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/ae352_runtime_profile.hpp")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/ae352_runtime_profile.hpp" AE352_COMPILED_PROFILE_HASH)
    string(APPEND AE352_PROTOCOL_HASHES "|${AE352_COMPILED_PROFILE_HASH}")
endif()
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt" AE352_CMAKE_HASH)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${PX4_CONFIG_FILE}")
file(SHA256 "${PX4_CONFIG_FILE}" AE352_BOARD_HASH)
# Non-default labels are overlays on default.px4board (see cmake/kconfig.cmake), so it is part of the identity too.
if(EXISTS "${PX4_BOARD_DIR}/default.px4board" AND NOT PX4_CONFIG_FILE STREQUAL "${PX4_BOARD_DIR}/default.px4board")
    file(SHA256 "${PX4_BOARD_DIR}/default.px4board" AE352_BASE_BOARD_HASH)
    string(APPEND AE352_BOARD_HASH "|${AE352_BASE_BOARD_HASH}")
endif()
string(SHA256 AE352_BUILD_HASH
    "${AE352_PX4_HISTORY}|${PX4_BOARD}|${AE352_BOARD_HASH}|${AE352_PROTOCOL_HASHES}|${AE352_WRAPPER_HASH}|${AE352_CONTROLLER_HASH}|${AE352_CONSTANTS_HASH}|${AE352_CMAKE_HASH}|${CMAKE_CXX_COMPILER_ID}|${CMAKE_CXX_COMPILER_VERSION}|${CMAKE_BUILD_TYPE}|double")
configure_file(identity.hpp.in identity.hpp @ONLY)
if(PX4_BOARD STREQUAL "px4_fmu-v6x")
    set(AE352_MODULE_SOURCE serial_controller.cpp)
    # Compile the canonical math with the cross-toolchain headers in isolation.
    # The NuttX module build uses -nostdinc++ and has no std::array.
    set(PORTABLE_OBJECT "${CMAKE_CURRENT_BINARY_DIR}/portable_compile.o")
    add_custom_command(
        OUTPUT "${PORTABLE_OBJECT}"
        COMMAND "${CMAKE_CXX_COMPILER}" -std=c++17 -Os -mcpu=cortex-m7 -mthumb
            -mfpu=fpv5-d16 -mfloat-abi=hard -fno-fast-math -ffp-contract=off
            -I "${CMAKE_CURRENT_BINARY_DIR}" -I "${CMAKE_CURRENT_SOURCE_DIR}" -fno-exceptions -fno-rtti
            -c "${CMAKE_CURRENT_SOURCE_DIR}/portable_compile.cpp" -o "${PORTABLE_OBJECT}"
        DEPENDS portable_compile.cpp controller.hpp controller_constants.hpp controller_tuning.hpp runtime_profile.hpp ae352_runtime_profile.hpp research_protocol.hpp
            "${CMAKE_CURRENT_BINARY_DIR}/identity.hpp"
        VERBATIM)
    add_custom_target(ae352_portable_compile DEPENDS "${PORTABLE_OBJECT}")
else()
    set(AE352_MODULE_SOURCE dits.cpp)
endif()
px4_add_module(
    MODULE modules__dits
    MAIN dits
    SRCS ${AE352_MODULE_SOURCE}
    MODULE_CONFIG ${AE352_MODULE_CONFIG}
    INCLUDES ${CMAKE_CURRENT_BINARY_DIR}
)
target_compile_features(modules__dits PRIVATE cxx_std_17)
target_compile_options(modules__dits PRIVATE -fno-fast-math -ffp-contract=off -Wno-float-equal)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(modules__dits PRIVATE -fno-reciprocal-math)
endif()

if(TARGET ae352_portable_compile)
    add_dependencies(modules__dits ae352_portable_compile)
    target_sources(modules__dits PRIVATE "${PORTABLE_OBJECT}")
endif()

if(PX4_BOARD STREQUAL "px4_sitl")
    add_custom_target(ae352_research
        COMMAND ${CMAKE_COMMAND} -E env --unset=PX4_SYS_AUTOSTART PX4_SIM_MODEL=shell $<TARGET_FILE:px4>
        WORKING_DIRECTORY ${PX4_BINARY_DIR}/rootfs
        DEPENDS px4
        USES_TERMINAL)
endif()
