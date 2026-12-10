cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME sojama_pajama_rajama)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
# Built-in ANC calibrations per board, written by Tests/cal_export.py (each file only
# compiles for its own board).
file(GLOB CAL_BUILTIN_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/cal_builtin_*.c)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/adau1372.c
    Core/Src/audio_clip.c
    Core/Src/audio.c
    Core/Src/uart_comm.c
    Core/Src/anc.c
    Core/Src/cal_store.c
    ${CAL_BUILTIN_SRC}
    Core/Src/codec_test.c
    # UART HAL driver (USART1 is set up in uart_comm.c, not in CubeMX)
    Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_uart.c
    Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_uart_ex.c
    # ADC HAL driver (ADC1 for the mics is set up in main.c, not in CubeMX)
    Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_adc.c
    Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_adc_ex.c
)

# Signal processing runs in the audio interrupt and is too slow unoptimized (-O0 is
# about 4x over the per-frame budget for ANC), so always build it with -O2.
set_source_files_properties(Core/Src/audio.c PROPERTIES COMPILE_OPTIONS "-O2")
# anc.c: -O3 with unrolled loops (its dot products are most of the per-sample time; no
# -ffast-math, which would break the NaN check behind its fault recovery). The end of
# calibration works out the in-band step size over ANC_BAND_CHUNK iterations per sample;
# 32 (esp_anc) pushed that block past the 8-frame budget at 160 MHz, 8 spreads it over
# 64 samples. Same results either way (Tests/anc_test.c).
set_source_files_properties(Core/Src/anc.c PROPERTIES
    COMPILE_OPTIONS "-O3;-funroll-loops"
    COMPILE_DEFINITIONS "ANC_BAND_CHUNK=8U")
# anc.c runs its per-sample code from RAM (section .data_anc_ramfunc, copied with .data
# at start-up), which makes the RAM load segment executable; that is intended.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--no-warn-rwx-segments)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    HAL_UART_MODULE_ENABLED
    HAL_ADC_MODULE_ENABLED
)

# Target hardware (see Core/Inc/board.h): NUCLEO = NUCLEO-U575ZI-Q dev board, the STM32
# makes the codec's MCLK (branch interim-demo's hardware); PCB = the project PCB with its
# 12.288 MHz oscillator. Change with: cmake -DBOARD=PCB (or NUCLEO) on the build directory.
set(BOARD "NUCLEO" CACHE STRING "Target hardware: NUCLEO or PCB")
set_property(CACHE BOARD PROPERTY STRINGS NUCLEO PCB)
if(NOT BOARD STREQUAL "NUCLEO" AND NOT BOARD STREQUAL "PCB")
    message(FATAL_ERROR "BOARD must be NUCLEO or PCB, not '${BOARD}'")
endif()
message("Board: " ${BOARD})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BOARD_${BOARD}=1)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
