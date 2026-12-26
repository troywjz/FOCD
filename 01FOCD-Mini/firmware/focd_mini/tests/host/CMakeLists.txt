cmake_minimum_required(VERSION 3.22)
project(focd_mini_host_tests C)
enable_testing()

function(mini_host_test name)
    add_executable(test_${name} test_${name}.c ${ARGN})
    target_compile_features(test_${name} PRIVATE c_std_11)
    target_compile_definitions(test_${name} PRIVATE USE_HAL_DRIVER STM32F103xB)
    target_include_directories(test_${name} PRIVATE ../../Core/Inc)
    target_include_directories(test_${name} SYSTEM PRIVATE
        ../../Drivers/STM32F1xx_HAL_Driver/Inc
        ../../Drivers/CMSIS/Device/ST/STM32F1xx/Include
        ../../Drivers/CMSIS/Include)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_${name} PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME ${name} COMMAND test_${name})
endfunction()

mini_host_test(bench_safety ../../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_iwdg.c)
mini_host_test(mini_frames ../../Core/Src/mini_frames.c)
mini_host_test(mini_spi ../../Core/Src/mini_frames.c)
target_include_directories(test_mini_spi PRIVATE ../board)
target_compile_definitions(test_mini_spi PRIVATE FOCD_BOARD_CHECK=1 FOCD_POR_CHECK=1 FOCD_SYNC_CHECK=1)
mini_host_test(current_stats ../../Core/Src/current_stats.c ../../Core/Src/mini_adc.c)
mini_host_test(mini_adc ../../Core/Src/mini_adc.c)
mini_host_test(mini_tone ../../Core/Src/mini_tone.c ../../Core/Src/mini_foc.c)
mini_host_test(mini_foc ../../Core/Src/mini_foc.c)
set(loop_sources rl_plant.c ../../Core/Src/mini_adc.c ../../Core/Src/mini_foc.c
    ../../Core/Src/mini_tone.c ../../Core/Src/mini_frames.c)
set(playback_core ../../Core/Src/mini_adc.c ../../Core/Src/mini_foc.c
    ../../Core/Src/mini_tone.c ../../Core/Src/mini_frames.c
    ../../Core/Src/mini_score.c ../../Core/Src/mini_playback.c)
set(playback_sources rl_plant.c ${playback_core})
mini_host_test(motor_loop ${loop_sources})
mini_host_test(rl_plant rl_plant.c)
mini_host_test(playback ${playback_sources})
foreach(tool mini_replay make_shadow)
    add_executable(${tool} ${tool}.c ${playback_sources})
    target_include_directories(${tool} PRIVATE ../../Core/Inc)
    target_compile_features(${tool} PRIVATE c_std_11)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${tool} PRIVATE -Wall -Wextra -Werror)
    endif()
    if(NOT MSVC)
        target_link_libraries(${tool} PRIVATE m)
    endif()
endforeach()
add_custom_command(OUTPUT shadow_vectors.h
    COMMAND make_shadow "${CMAKE_CURRENT_BINARY_DIR}/shadow_vectors.h"
    DEPENDS make_shadow VERBATIM)
mini_host_test(shadow ../shadow/shadow.c shadow_vectors.h ${playback_core})
target_include_directories(test_shadow PRIVATE . ../shadow "${CMAKE_CURRENT_BINARY_DIR}")

find_package(Python3 3.10 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME midi_events COMMAND ${Python3_EXECUTABLE} -B
             ${CMAKE_CURRENT_SOURCE_DIR}/test_midi_events.py -v)
    add_test(NAME replay_pipeline COMMAND ${Python3_EXECUTABLE} -B
             ${CMAKE_CURRENT_SOURCE_DIR}/test_replay.py $<TARGET_FILE:mini_replay>)
endif()
if(NOT MSVC)
    target_link_libraries(test_mini_foc PRIVATE m)
    target_link_libraries(test_motor_loop PRIVATE m)
    target_link_libraries(test_rl_plant PRIVATE m)
    target_link_libraries(test_playback PRIVATE m)
endif()
