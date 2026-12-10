cmake_minimum_required(VERSION 3.24)
project(C552_R00 LANGUAGES C)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Generic" OR NOT CMAKE_C_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR "Configure with the r00-debug preset and the Arm GNU toolchain.")
endif()

include(cmake/sources.cmake)
set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32c552xe_flash.ld")
set(hso "${CMAKE_CURRENT_SOURCE_DIR}/middleware/motorcontrol/Middlewares/libHSO/GCC")

add_executable(C552_R00.elf ${R00_SOURCES})
set_target_properties(C552_R00.elf PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED YES
    LINK_DEPENDS "${linker_script}"
)
target_include_directories(C552_R00.elf PRIVATE
    project
    arch/cmsis/CMSIS/Core/Include
    middleware/motorcontrol/Middlewares/MCLib/Inc
    stm32c5xx_dfp/Include
    stm32c5xx_drivers/hal
    stm32c5xx_drivers/ll
    project/generated/hal
    project/generated/middleware
)
target_compile_definitions(C552_R00.elf PRIVATE STM32C552xx USE_EXTERNAL_ENV)
# Match the IAR enum and plain-char ABI used by the motor-control libraries.
target_compile_options(C552_R00.elf PRIVATE
    -O2 -g3 -ffunction-sections -fdata-sections -fsigned-char -fshort-enums
)
target_link_options(C552_R00.elf PRIVATE
    --specs=nano.specs
    "LINKER:--gc-sections"
    "LINKER:--print-memory-usage"
    "LINKER:-T,${linker_script}"
    "LINKER:-Map,${CMAKE_CURRENT_BINARY_DIR}/C552_R00.map"
)
target_link_libraries(C552_R00.elf PRIVATE
    "-Wl,--start-group"
    "${hso}/libHSO_M33.a"
    "${hso}/libImpedCorr_M33.a"
    "${hso}/libPolPulse_M33.a"
    "${hso}/libRsEst_M33.a"
    "${hso}/libRsTemp_M33.a"
    m
    "-Wl,--end-group"
)

add_custom_target(r00_hex ALL
    DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/C552_R00.hex"
)
add_custom_command(
    OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/C552_R00.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:C552_R00.elf>" C552_R00.hex
    DEPENDS C552_R00.elf
    VERBATIM
)
