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
set(CMAKE_PROJECT_NAME focd_mini)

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
    Core/Src/bench_safety.c
    Core/Src/mini_frames.c
    Core/Src/mini_spi.c
    Core/Src/mini_adc.c
    Core/Src/mini_foc.c
    Core/Src/mini_tone.c
    Core/Src/mini_score.c
    Core/Src/mini_playback.c
)

# Explicitly opt into the synthetic RAM-only comparison. Default M1 stays isolated.
option(FOCD_SHADOW "Replay host-generated test vectors without actuation" OFF)
option(FOCD_BOARD_CHECK "Inhibited single-pass SPI/ADC bring-up and synthetic computation" OFF)
option(FOCD_POR_CHECK "Include manual one-shot DRV fault clear in the lab build" OFF)
option(FOCD_SYNC_CHECK "No-motor, one-shot DRV/ADC calibration with internal TIM1 trigger" OFF)
if(FOCD_SYNC_CHECK)
    if(FOCD_BOARD_CHECK OR FOCD_SHADOW OR FOCD_POR_CHECK)
        message(FATAL_ERROR "Use a separate build tree for FOCD_SYNC_CHECK")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/current_sync.c Core/Src/current_stats.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_SYNC_CHECK=1)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_sync)
endif()
if(FOCD_POR_CHECK AND NOT FOCD_BOARD_CHECK)
    message(FATAL_ERROR "FOCD_POR_CHECK requires FOCD_BOARD_CHECK")
endif()
if(FOCD_BOARD_CHECK)
    set(FOCD_SHADOW ON)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE tests/board/board_check.c)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE tests/board)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_BOARD_CHECK=1)
    if(FOCD_POR_CHECK)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_POR_CHECK=1)
    endif()
endif()
if(FOCD_SHADOW)
    # Optimize only the math/replay units. Keep driver timing and HAL flags unchanged.
    set_source_files_properties(Core/Src/mini_foc.c Core/Src/mini_tone.c
        Core/Src/mini_playback.c Core/Src/mini_score.c Core/Src/mini_adc.c
        Core/Src/mini_frames.c tests/shadow/shadow.c
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3;-flto>")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "$<$<CONFIG:Release>:-O3;-flto>")
    set(vectors_dir "${CMAKE_CURRENT_SOURCE_DIR}/build/play_host")
    if(NOT EXISTS "${vectors_dir}/shadow_vectors.h")
        message(FATAL_ERROR "Build tests/host in build/play_host first")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE tests/shadow/shadow.c)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE tests/shadow tests/host "${vectors_dir}")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_SHADOW=1)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_shadow)
    if(FOCD_BOARD_CHECK)
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_board_check)
    endif()
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
