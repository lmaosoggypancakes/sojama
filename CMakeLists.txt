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
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/adau1372.c
    Core/Src/audio_clip.c
    Core/Src/audio.c
    Core/Src/uart_comm.c
    Core/Src/anc.c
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
set_source_files_properties(Core/Src/anc.c Core/Src/audio.c PROPERTIES COMPILE_OPTIONS "-O2")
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

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
