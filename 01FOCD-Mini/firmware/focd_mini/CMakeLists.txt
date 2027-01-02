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
add_library(focd_motion_core STATIC EXCLUDE_FROM_ALL
    Core/Src/motor_motion.c Core/Src/motion_mailbox.c Core/Src/motion_runtime.c
    Core/Src/motion_service.c Core/Src/motion_endpoint.c Core/Src/motion_commission.c Core/Src/motion_cadence.c Core/Src/motion_guard.c
    Core/Src/motion_music.c Core/Src/mini_score.c Core/Src/mini_tone.c
    Core/Src/encoderless.c Core/Src/motion_supply.c
    Core/Src/mini_adc.c Core/Src/mini_frames.c Core/Src/mini_foc.c)
target_include_directories(focd_motion_core PUBLIC Core/Inc)
target_compile_features(focd_motion_core PUBLIC c_std_11)
target_compile_options(focd_motion_core PRIVATE -Wall -Wextra -Werror "$<$<CONFIG:Release>:-O3>")
add_library(focd_motion_stm32 STATIC EXCLUDE_FROM_ALL Core/Src/motion_pwm.c)
target_include_directories(focd_motion_stm32 PUBLIC Core/Inc)
target_include_directories(focd_motion_stm32 SYSTEM PRIVATE
    Drivers/STM32F1xx_HAL_Driver/Inc Drivers/CMSIS/Device/ST/STM32F1xx/Include Drivers/CMSIS/Include)
target_compile_definitions(focd_motion_stm32 PRIVATE USE_HAL_DRIVER STM32F103xB)
target_compile_features(focd_motion_stm32 PRIVATE c_std_11)
target_compile_options(focd_motion_stm32 PRIVATE -Wall -Wextra -Werror "$<$<CONFIG:Release>:-O3>")
target_link_libraries(focd_motion_stm32 PUBLIC focd_motion_core)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32F103xx_FLASH.ld")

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
option(FOCD_LIVE_CHECK "Follow calibration with real JEOC to RAM-only FOC/SVPWM" OFF)
option(FOCD_MUSIC_CHECK "Inhibited 2804 rehearsal with live SSI and ADC" OFF)
option(FOCD_PULSE_CHECK "Internal TIM1 one-pulse and gate capture, all bridge pins inhibited" OFF)
option(FOCD_BRAKE_CHECK "Measure PA6 break shutdown after isolated ADC calibration" OFF)
option(FOCD_JOG_CHECK "Dedicated single fixed-axis impulse fixture, motor can move" OFF)
option(FOCD_FIELD_CHECK "One isolated bipolar response survey, motor can move" OFF)
option(FOCD_STEP_CHECK "Bounded six-sector commissioning fixture, motor can move" OFF)
option(FOCD_SWEEP_CHECK "Longer two-electrical-turn start test, motor can move" OFF)
option(FOCD_PLAYER "Fixed-axis, host-supervised melody fixture, motor can move" OFF)
option(FOCD_MOTION "Commissioned, host-supervised closed-loop motion image" OFF)
option(FOCD_MOTION_ADC_TRACE "Reuse the MOL3 zero buffer for a 400-frame ADC fault trace" OFF)
if(FOCD_MOTION_ADC_TRACE AND NOT FOCD_MOTION)
    message(FATAL_ERROR "FOCD_MOTION_ADC_TRACE needs FOCD_MOTION=ON")
endif()
set(FOCD_MOTION_CURRENT_GAIN_MV_A "1200" CACHE STRING "MOC1/MOL1 current-sense gain in mV/A (150,300,600,1200)")
set_property(CACHE FOCD_MOTION_CURRENT_GAIN_MV_A PROPERTY STRINGS 150 300 600 1200)
set(FOCD_MOTION_PHASE_LIMIT_MA "150" CACHE STRING "Explicit bench phase cutoff in mA (150 default, 200 one-shot trial)")
option(FOCD_MOTION_RECITAL "Enable buffered stator audio on the interleaved bench" OFF)
option(FOCD_MOTION_SERVO "Compact calibration and motion-only runtime" OFF)
option(FOCD_SERVO_FIELD "Bench-only synchronized 3S current-field trajectory" OFF)
option(FOCD_SERVO_MONITOR "Field bench: inhibited environment and ADC event evidence" OFF)
option(FOCD_SERVO_REMOUNT "3S field bench with the 2027-01-02 ring calibration" OFF)
option(FOCD_SERVO_REVERSE_ADC "Monitor only: sample W,V,U and restore U,V,W before processing" OFF)
option(FOCD_SERVO_PAIRED_ADC "Bench-only paired ADC1/ADC2 sampling on the 3S remount" OFF)
if(FOCD_SERVO_PAIRED_ADC AND (NOT FOCD_SERVO_MONITOR OR NOT FOCD_SERVO_REMOUNT OR
   FOCD_SERVO_REVERSE_ADC OR NOT FOCD_MOTION_PHASE_LIMIT_MA STREQUAL "150"))
    message(FATAL_ERROR "Paired ADC needs the remount monitor, 150 mA and fixed rank ordering")
endif()
if(FOCD_SERVO_REVERSE_ADC AND NOT FOCD_SERVO_MONITOR)
    message(FATAL_ERROR "Reverse ADC order requires MotionServoMonitor")
endif()
if(FOCD_SERVO_REMOUNT AND NOT FOCD_SERVO_FIELD)
    message(FATAL_ERROR "Remounted ring requires MotionServoField")
endif()
if(FOCD_SERVO_MONITOR AND NOT FOCD_SERVO_FIELD)
    message(FATAL_ERROR "Servo monitor requires MotionServoField")
endif()
set(FOCD_SERVO_RIPPLE_MA "0" CACHE STRING "Bench map clip in mA, 0 disables the whole profile, calibrated value 96")
if(NOT FOCD_SERVO_RIPPLE_MA MATCHES "^([0-9]|[1-8][0-9]|9[0-6])$" OR
   (NOT FOCD_MOTION_SERVO AND NOT FOCD_SERVO_RIPPLE_MA STREQUAL "0"))
    message(FATAL_ERROR "Ripple compensation requires MotionServo and 0..96 mA")
endif()
set(FOCD_MOTION_CONTROL_DIVIDER "1" CACHE STRING "FOC period in ADC frames: 1=50 us, 2=100 us with interleaved SSI")
option(FOCD_MOTION_ALLOW_WEAK_MAGNET "Bounded weak-field bench operation with CRC and continuity gates" OFF)
if(FOCD_MOTION_ALLOW_WEAK_MAGNET AND NOT FOCD_MOTION_CONTROL_DIVIDER STREQUAL "2")
    message(FATAL_ERROR "Weak-field bench operation requires interleaved control")
endif()
if(NOT FOCD_MOTION_CONTROL_DIVIDER MATCHES "^(1|2)$")
    message(FATAL_ERROR "Unsupported motion control divider")
endif()
if(NOT FOCD_MOTION_PHASE_LIMIT_MA MATCHES "^(150|200)$")
    message(FATAL_ERROR "Unsupported bench phase cutoff")
endif()
if(NOT FOCD_MOTION_CURRENT_GAIN_MV_A MATCHES "^(150|300|600|1200)$")
    message(FATAL_ERROR "Unsupported DRV8316 current-sense gain")
endif()
option(FOCD_RUNTIME_FLASH "Place the non-inlined runtime on the Flash instruction bus" OFF)
option(FOCD_CPU_BENCH "Inhibited logic-only CPU and ADC timing diagnostic" OFF)
option(FOCD_CPU_BENCH_SSI "Add real SSI wire timing to the inhibited CPU diagnostic" OFF)
option(FOCD_CPU_BENCH_SSI_DMA "Overlap SSI DMA and ADC in the inhibited diagnostic" OFF)
option(FOCD_CPU_PROFILE "Instrument CPU diagnostic sub-sections" OFF)
option(FOCD_ADC_PROFILE "Instrument inhibited ADC diagnostic composition" OFF)
option(FOCD_DMA_FRONTEND_FLASH "Place diagnostic receive functions on the Flash code bus" OFF)
if(FOCD_DMA_FRONTEND_FLASH AND NOT FOCD_CPU_BENCH_SSI_DMA)
    message(FATAL_ERROR "FOCD_DMA_FRONTEND_FLASH needs FOCD_CPU_BENCH_SSI_DMA=ON")
endif()
if(FOCD_ADC_PROFILE AND NOT FOCD_CPU_BENCH_SSI_DMA)
    message(FATAL_ERROR "FOCD_ADC_PROFILE needs FOCD_CPU_BENCH_SSI_DMA=ON")
endif()
if(FOCD_CPU_BENCH AND NOT FOCD_MOTION)
    message(FATAL_ERROR "FOCD_CPU_BENCH needs FOCD_MOTION kernels in a separate build tree")
endif()
if(FOCD_CPU_BENCH_SSI AND NOT FOCD_CPU_BENCH)
    message(FATAL_ERROR "FOCD_CPU_BENCH_SSI needs FOCD_CPU_BENCH=ON")
endif()
if(FOCD_CPU_BENCH_SSI_DMA AND NOT FOCD_CPU_BENCH_SSI)
    message(FATAL_ERROR "FOCD_CPU_BENCH_SSI_DMA needs FOCD_CPU_BENCH_SSI=ON")
endif()
if(FOCD_MOTION_SERVO AND (NOT FOCD_MOTION OR FOCD_MOTION_RECITAL OR FOCD_MOTION_ADC_TRACE OR
   FOCD_CPU_BENCH OR FOCD_RUNTIME_FLASH OR NOT FOCD_MOTION_CONTROL_DIVIDER STREQUAL "2"))
    message(FATAL_ERROR "MotionServo requires interleaved motion without recital, trace, CPU bench or Flash runtime")
endif()
if(FOCD_SERVO_FIELD AND (NOT FOCD_MOTION_SERVO OR NOT FOCD_SERVO_RIPPLE_MA STREQUAL "96" OR
   FOCD_MOTION_ALLOW_WEAK_MAGNET OR NOT FOCD_MOTION_CURRENT_GAIN_MV_A STREQUAL "1200" OR
   NOT FOCD_MOTION_PHASE_LIMIT_MA STREQUAL "150"))
    message(FATAL_ERROR "Field tracking requires the calibrated MotionServoRipple 150 mA bench configuration")
endif()
if(FOCD_MOTION_SERVO)
    if(FOCD_SERVO_FIELD)
        target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-Wl,--undefined=servo_field_profile")
    endif()
    find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/config/servo_resources.json" servo_policy)
    string(JSON servo_stack GET "${servo_policy}" stack_bytes)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS config/servo_resources.json)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-Wl,--defsym=__servo_stack_bytes=${servo_stack}")
    # Recheck even when an incremental build reuses an unchanged ELF.
    add_custom_target(servo_resources ALL
        COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>"
                "${CMAKE_CURRENT_BINARY_DIR}/focd_mini_motion.bin"
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tools/verify_resources.py"
                --elf "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" --nm "${CMAKE_NM}"
                --objdump "${CMAKE_OBJDUMP}" --objcopy "${CMAKE_OBJCOPY}"
        DEPENDS ${CMAKE_PROJECT_NAME} VERBATIM)
endif()
if(FOCD_MOTION)
    if(FOCD_SHADOW OR FOCD_BOARD_CHECK OR FOCD_POR_CHECK OR FOCD_SYNC_CHECK OR
       FOCD_LIVE_CHECK OR FOCD_MUSIC_CHECK OR FOCD_PULSE_CHECK OR FOCD_BRAKE_CHECK OR
       FOCD_JOG_CHECK OR FOCD_FIELD_CHECK OR FOCD_STEP_CHECK OR FOCD_SWEEP_CHECK OR FOCD_PLAYER)
        message(FATAL_ERROR "Keep the motion image separate from all bench fixtures")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motion_board.c Core/Src/current_stats.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_MOTION=1
        FOCD_MOTION_CURRENT_GAIN_MV_A=${FOCD_MOTION_CURRENT_GAIN_MV_A}
        FOCD_MOTION_PHASE_LIMIT_MA=${FOCD_MOTION_PHASE_LIMIT_MA}
        FOCD_MOTION_CONTROL_DIVIDER=${FOCD_MOTION_CONTROL_DIVIDER}
        FOCD_MOTION_ALLOW_WEAK_MAGNET=$<BOOL:${FOCD_MOTION_ALLOW_WEAK_MAGNET}>)
    if(FOCD_MOTION_ADC_TRACE)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_MOTION_ADC_TRACE=1)
    endif()
    target_link_libraries(${CMAKE_PROJECT_NAME} focd_motion_stm32)
    target_compile_definitions(focd_motion_core PRIVATE FOCD_MOTION_CONTROL_DIVIDER=${FOCD_MOTION_CONTROL_DIVIDER})
    target_compile_definitions(focd_motion_core PRIVATE FOCD_MOTION_ALLOW_WEAK_MAGNET=$<BOOL:${FOCD_MOTION_ALLOW_WEAK_MAGNET}>)
    target_compile_definitions(focd_motion_stm32 PRIVATE FOCD_MOTION_CONTROL_DIVIDER=${FOCD_MOTION_CONTROL_DIVIDER})
    # Cross-module ISR validation is on the real 50 us path. Match the
    # established live/music fixtures' Release LTO; retain hardware deadlines.
    set_property(TARGET focd_motion_core focd_motion_stm32 PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
    foreach(motion_target focd_motion_core focd_motion_stm32 ${CMAKE_PROJECT_NAME})
        if(FOCD_MOTION_SERVO)
            target_compile_definitions(${motion_target} PRIVATE FOCD_MOTION_SERVO=1)
            if(FOCD_SERVO_FIELD)
                target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_FIELD=1)
            endif()
            if(FOCD_SERVO_REMOUNT)
                target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_REMOUNT=1)
            endif()
            if(FOCD_SERVO_PAIRED_ADC)
                target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_PAIRED_ADC=1)
            endif()
            if(FOCD_SERVO_REVERSE_ADC)
                target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_REVERSE_ADC=1)
            endif()
            if(FOCD_SERVO_MONITOR)
                target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_MONITOR=1)
            endif()
            target_compile_definitions(${motion_target} PRIVATE FOCD_SERVO_RIPPLE_MA=${FOCD_SERVO_RIPPLE_MA})
        endif()
        if(FOCD_MOTION_RECITAL)
            if(NOT FOCD_MOTION_CONTROL_DIVIDER STREQUAL "2")
                message(FATAL_ERROR "Recital requires interleaved control")
            endif()
            target_compile_definitions(${motion_target} PRIVATE FOCD_MOTION_RECITAL=1)
        endif()
        target_compile_definitions(${motion_target} PRIVATE "$<$<CONFIG:Release>:FOCD_MOTION_RAM=1>")
    endforeach()
    if(FOCD_RUNTIME_FLASH)
        target_compile_definitions(focd_motion_core PRIVATE FOCD_RUNTIME_FLASH=1)
    endif()
    target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE "$<$<CONFIG:Release>:-O3;-flto>")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "$<$<CONFIG:Release>:-O3;-flto>")
    # The music ISR shares these units with the app target. Use speed-oriented
    # code generation for Release; the real frame deadline is still enforced.
    set_source_files_properties(Core/Src/motion_board.c Core/Src/mini_foc.c Core/Src/mini_adc.c Core/Src/mini_spi.c
        Core/Src/mini_frames.c Core/Src/mini_score.c Core/Src/mini_tone.c
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>")
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_motion)
    if(FOCD_CPU_BENCH)
        if(FOCD_CPU_PROFILE)
            target_compile_definitions(focd_motion_core PRIVATE FOCD_CPU_PROFILE=1)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_CPU_PROFILE=1)
        endif()
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motion_cpu_bench.c
            Core/Src/logic_adc_timing.c Core/Src/logic_bench_runner.c)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_CPU_BENCH=1)
        if(FOCD_CPU_BENCH_SSI)
            target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/logic_ssi_timing.c)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_CPU_BENCH_SSI=1)
        endif()
        if(FOCD_CPU_BENCH_SSI_DMA)
            target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/logic_ssi_dma.c)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_CPU_BENCH_SSI_DMA=1)
        endif()
        if(FOCD_ADC_PROFILE)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_ADC_PROFILE=1)
        endif()
        if(FOCD_DMA_FRONTEND_FLASH)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_DMA_FRONTEND_FLASH=1)
        endif()
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_logic_bench)
    endif()
endif()
if(FOCD_PLAYER)
    if(FOCD_STEP_CHECK OR FOCD_SWEEP_CHECK OR FOCD_JOG_CHECK OR FOCD_FIELD_CHECK)
        message(FATAL_ERROR "Do not combine the player with a rotation fixture")
    endif()
    set(FOCD_FIELD_CHECK ON)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_song.c Core/Src/motor_player.c
        Core/Src/encoder_audit.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_PLAYER=1)
    set_source_files_properties(Core/Src/motor_song.c Core/Src/motor_player.c
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>")
endif()
if(FOCD_SWEEP_CHECK)
    if(FOCD_STEP_CHECK)
        message(FATAL_ERROR "Select one commissioning duration")
    endif()
    set(FOCD_STEP_CHECK ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_SWEEP_CHECK=1)
endif()
if(FOCD_STEP_CHECK)
    if(FOCD_FIELD_CHECK OR FOCD_JOG_CHECK)
        message(FATAL_ERROR "Keep the six-sector fixture separate")
    endif()
    set(FOCD_FIELD_CHECK ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_STEP_CHECK=1)
endif()
if(FOCD_FIELD_CHECK)
    if(FOCD_JOG_CHECK)
        message(FATAL_ERROR "Do not combine a response survey and a jog")
    endif()
    set(FOCD_JOG_CHECK ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_FIELD_CHECK=1)
endif()
if(FOCD_JOG_CHECK)
    set(FOCD_BRAKE_CHECK ON)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/bench_jog.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_JOG_CHECK=1)
    set_source_files_properties(Core/Src/bench_jog.c PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>")
endif()
if(FOCD_BRAKE_CHECK)
    if(FOCD_LIVE_CHECK OR FOCD_MUSIC_CHECK OR FOCD_PULSE_CHECK)
        message(FATAL_ERROR "Break capture requires its own image")
    endif()
    set(FOCD_SYNC_CHECK ON)
endif()
if(FOCD_PULSE_CHECK)
    if(FOCD_MUSIC_CHECK OR FOCD_SYNC_CHECK OR FOCD_LIVE_CHECK OR FOCD_BOARD_CHECK OR FOCD_POR_CHECK OR FOCD_SHADOW)
        message(FATAL_ERROR "Use a separate image for the internal pulse measurement")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/pulse_check.c Core/Src/stator_pulse.c
        Core/Src/mini_recital.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_PULSE_CHECK=1)
    set_source_files_properties(Core/Src/pulse_check.c Core/Src/stator_pulse.c Core/Src/mini_foc.c
        Core/Src/mini_score.c Core/Src/mini_tone.c PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>")
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_pulse)
endif()
if(FOCD_LIVE_CHECK AND FOCD_MUSIC_CHECK)
    message(FATAL_ERROR "Select one feedback experiment per image")
endif()
if(FOCD_LIVE_CHECK OR FOCD_MUSIC_CHECK)
    set(FOCD_SYNC_CHECK ON)
endif()
if(FOCD_SYNC_CHECK)
    if(FOCD_BOARD_CHECK OR FOCD_SHADOW OR FOCD_POR_CHECK)
        message(FATAL_ERROR "Use a separate build tree for FOCD_SYNC_CHECK")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/current_sync.c Core/Src/current_stats.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_SYNC_CHECK=1)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_sync)
    if(FOCD_BRAKE_CHECK)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_BRAKE_CHECK=1)
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_brake)
        if(FOCD_JOG_CHECK)
            set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_jog)
            if(FOCD_FIELD_CHECK)
                set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_field)
                if(FOCD_PLAYER)
                    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_player)
                endif()
                if(FOCD_STEP_CHECK)
                    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_step)
                    if(FOCD_SWEEP_CHECK)
                        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_sweep)
                    endif()
                endif()
            endif()
        endif()
    endif()
    if(FOCD_LIVE_CHECK)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/live_foc.c)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_LIVE_CHECK=1)
        set_source_files_properties(Core/Src/live_foc.c Core/Src/mini_adc.c
            Core/Src/mini_foc.c Core/Src/current_sync.c Core/Src/current_stats.c
            PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3;-flto>")
        target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "$<$<CONFIG:Release>:-O3;-flto>")
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_live)
    elseif(FOCD_MUSIC_CHECK)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/mini_recital.c Core/Src/music_check.c
            Core/Src/recital_model.c)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOCD_MUSIC_CHECK=1)
        set_source_files_properties(Core/Src/mini_recital.c Core/Src/music_check.c Core/Src/recital_model.c
            Core/Src/mini_playback.c Core/Src/mini_score.c Core/Src/mini_tone.c
            Core/Src/mini_frames.c Core/Src/mini_foc.c Core/Src/mini_adc.c
            Core/Src/current_sync.c Core/Src/current_stats.c
            PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3;-flto>")
        target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "$<$<CONFIG:Release>:-O3;-flto>")
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME focd_mini_music)
    endif()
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
