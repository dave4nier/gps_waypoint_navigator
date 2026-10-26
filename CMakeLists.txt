cmake_minimum_required(VERSION 3.20)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/target.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/starm-clang.cmake)

project(gps_waypoint_navigator C CXX ASM)

set(VL53_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/vl53l1x-st-api-arduino/vl53l1x-st-api)
set(ICM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/SparkFun_ICM-20948_ArduinoLibrary/src/util)

set(VL53_SOURCES
    ${VL53_DIR}/vl53l1_api.c
    ${VL53_DIR}/vl53l1_api_calibration.c
    ${VL53_DIR}/vl53l1_api_core.c
    ${VL53_DIR}/vl53l1_api_debug.c
    ${VL53_DIR}/vl53l1_api_preset_modes.c
    ${VL53_DIR}/vl53l1_api_strings.c
    ${VL53_DIR}/vl53l1_core.c
    ${VL53_DIR}/vl53l1_core_support.c
    ${VL53_DIR}/vl53l1_error_strings.c
    ${VL53_DIR}/vl53l1_register_funcs.c
    ${VL53_DIR}/vl53l1_silicon_core.c
    ${VL53_DIR}/vl53l1_wait.c
)

add_executable(${PROJECT_NAME}
    Src/main.c
    Src/board.c
    Src/navigation.c
    Src/sensors.c
    Src/vl53l1_platform.c
    Src/startup_stm32f439xx.S
    Src/syscall.c
    Src/sysmem.c
    ${ICM_DIR}/ICM_20948_C.c
    ${VL53_SOURCES}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    Inc
    ${ICM_DIR}
    ${VL53_DIR}
)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${CPU_FLAGS}
    -mfloat-abi=hard
    -mfpu=fpv4-sp-d16
    -mthumb
    -ffunction-sections
    -fdata-sections
    -Wall
    -Wextra
    -Wno-unused-parameter
    $<$<CONFIG:Debug>:-O0>
    $<$<CONFIG:Debug>:-g3>
    $<$<CONFIG:Release>:-Oz>
    $<$<CONFIG:Release>:-flto>
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    RTE_DEVICE_STARTUP_STM32F4XX
)

configure_file(stm32f439xi_flash.ld ${CMAKE_CURRENT_BINARY_DIR}/stm32f439xi_flash.ld COPYONLY)

target_link_options(${PROJECT_NAME} PRIVATE
    ${CPU_FLAGS}
    -mfloat-abi=hard
    -mfpu=fpv4-sp-d16
    -mthumb
    -T${CMAKE_CURRENT_BINARY_DIR}/stm32f439xi_flash.ld
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    $<$<CONFIG:Release>:-flto>
    -Wl,--start-group
    -lc
    -lm
    -lc++
    -lc++abi
    -Wl,--end-group
)

set_target_properties(${PROJECT_NAME} PROPERTIES
    SUFFIX ".elf"
    LINK_DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/stm32f439xi_flash.ld
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMENT "Generating binary file from ELF"
)
