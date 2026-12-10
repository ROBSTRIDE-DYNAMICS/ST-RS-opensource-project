set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_OBJECT_PATH_MAX 230)

# Prefer a toolchain on PATH; otherwise look in the STM32CubeIDE bundles.
file(GLOB cube_gcc_dirs LIST_DIRECTORIES TRUE
    "$ENV{LOCALAPPDATA}/STM32Cube/bundles/gnu-tools-for-stm32/*/bin"
)
list(SORT cube_gcc_dirs COMPARE NATURAL ORDER DESCENDING)
find_program(CMAKE_C_COMPILER NAMES arm-none-eabi-gcc
    PATHS ${cube_gcc_dirs}
    REQUIRED
)
get_filename_component(gcc_bin "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(CMAKE_OBJCOPY NAMES arm-none-eabi-objcopy
    HINTS "${gcc_bin}" NO_DEFAULT_PATH REQUIRED
)
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard")
