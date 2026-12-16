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
set(CMAKE_PROJECT_NAME rt-core)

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

# T77: the generated Src/sysmem.c (a working newlib _sbrk, not editable: no USER CODE block) is
# dropped from the target and User/sbrk_fail.c (an _sbrk that always fails, invariant 5) is built
# instead. This survives a CubeMX regeneration, which rewrites only cmake/stm32cubemx.
get_target_property(RT_CORE_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
list(FILTER RT_CORE_SOURCES EXCLUDE REGEX "Src/sysmem\\.c$")
set_property(TARGET ${CMAKE_PROJECT_NAME} PROPERTY SOURCES ${RT_CORE_SOURCES})

# T13a: FreeRTOS is fully static (invariant 5). The generated cmake/stm32cubemx/CMakeLists.txt always
# compiles MemMang/heap_4.c into the FreeRTOS object library (CubeMX cannot turn it off with
# CMSIS_V2) and heap_4.c is an #error without dynamic allocation; drop it here, where a
# regeneration does not reach (same technique as sysmem.c above). No other heap_N.c is built.
get_target_property(RT_CORE_FREERTOS_SOURCES FreeRTOS SOURCES)
list(FILTER RT_CORE_FREERTOS_SOURCES EXCLUDE REGEX "MemMang/heap_[0-9]\\.c$")
set_property(TARGET FreeRTOS PROPERTY SOURCES ${RT_CORE_FREERTOS_SOURCES})

# T13a: the DMA buffer section (a second linker script, not generated: CubeMX rewrites the main
# one). User/dma_buffer.ld places .dma_buffer at the start of D2 SRAM1, sized and aligned as the
# MPU non-cacheable region configured in the .ioc (MPU_Config region 1).
# The fragment must precede the main -T script (ld resolves INSERT only that way), so it is put at
# the front of the linker flags that the toolchain file filled with the main script.
set(CMAKE_EXE_LINKER_FLAGS "-T \"${CMAKE_CURRENT_SOURCE_DIR}/User/dma_buffer.ld\" ${CMAKE_EXE_LINKER_FLAGS}")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/User/dma_buffer.ld)
# T13c slice 2: the derived-signal block and its task stack in AXI SRAM (D-088 item 2), same technique.
set(CMAKE_EXE_LINKER_FLAGS "-T \"${CMAKE_CURRENT_SOURCE_DIR}/User/axi_sram.ld\" ${CMAKE_EXE_LINKER_FLAGS}")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/User/axi_sram.ld)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    User/boot_checks.c
    User/can_port_fdcan.c
    # Pure HAL-free policy and filter logic, host-tested (tests/host)
    ../src/hal/can_frame.c
    ../src/hal/can_filter_plan.c
    ../src/hal/can_tx_policy.c
    ../src/hal/can_port_layout.c
    ../src/hal/adxl345_core.c
    User/dma_region.c
    User/axi_sram.c
    User/rtos_static.c
    User/sbrk_fail.c
    # T13b slice 2: watchdog supervision (alive counters), DWT/WCET probes, run-time stats
    User/hal_atomic_m7.c
    User/watchdog.c
    User/rt_stats.c
    ../src/services/alive.c
    ../src/services/alive_core.c
    ../src/services/wdg_sup.c
    ../src/services/wcet_core.c
    # T13c slice 1: the comms task and the EKF task (User/rt_tasks.c) run the portable app body
    # (src/app/rt_app.c) and every service and feature it uses: the same files as the
    # vehicle_rtcore_logic and vehicle_rtcore_fw libraries of src/CMakeLists.txt (tools/check_image_sources.py
    # keeps the two lists equal, CI), with the Cortex-M7 bindings of the
    # HAL below. The derived-signal task (D-070, slice 2) steps features/derived.
    User/rt_tasks.c
    User/hal_time_m7.c
    User/imu_unbound.c
    User/power_io_unbound.c
    ../src/app/comms.c
    ../src/app/rt_app.c
    ../src/features/uds/isotp_core.c
    ../src/features/uds/dtc_snapshot_core.c
    ../src/features/uds/uds_client_core.c
    ../src/features/uds/uds_server_core.c
    ../src/features/vehicle_republish/vehicle_republish_core.c
    ../src/features/heartbeat/heartbeat_core.c
    ../src/features/safety_hb/safety_hb_core.c
    ../src/features/power/keyoff_core.c
    ../src/features/power/keyoff_glue_core.c
    ../src/services/can_sm_core.c
    ../src/services/com_core.c
    ../src/services/imu_core.c
    ../src/services/lean_health_core.c
    ../src/services/ride_records_core.c
    ../src/services/log_block.c
    ../src/services/fft.c
    ../src/services/fft_tables.c
    ../src/features/vibration/vib_core.c
    ../src/features/spark/spark_core.c
    ../src/features/cornering/lean_core.c
    ../src/features/cornering/lean_tx_core.c
    ../src/services/timebase.c
    ../src/services/can_if.c
    ../src/services/can_sm.c
    ../src/services/vehicle_signals.c
    ../src/services/diag.c
    ../src/services/com.c
    ../src/services/snapshot.c
    ../src/services/imu.c
    ../src/services/lean_health.c
    ../src/services/derived_inputs.c
    ../src/services/ride_records.c
    ../src/services/tester_epoch.c
    ../src/services/tester_quality.c
    ../src/services/power_io.c
    ../src/services/log.c
    ../src/features/uds/isotp_link.c
    ../src/features/uds/uds_client.c
    ../src/features/uds/uds_server.c
    ../src/features/vehicle_republish/vehicle_republish.c
    ../src/features/heartbeat/heartbeat.c
    ../src/features/safety_hb/safety_hb.c
    ../src/features/power/keyoff.c
    ../src/features/cornering/lean.c
    ../src/features/cornering/lean_tx.c
    ../src/features/derived/derived_core.c
    ../src/features/derived/derived_formulas.c
    ../src/features/derived/derived_step.c
    ../src/features/derived/derived_init.c
    ../src/features/derived/derived_d103.c
    ../src/features/derived/derived_d103_events.c
    ../src/features/derived/derived_gear.c
    ../src/features/derived/derived_ride.c
    ../src/features/derived/derived_ride_final.c
    ../src/features/derived/derived_windows.c
    ../src/features/derived/derived_windows_setup.c
    ../src/features/derived/derived_windows_value.c
    ../src/features/derived/derived.c
    ../src/features/derived/derived_log.c
    # Generated code of vehicle-defs (pack/unpack, E2E, DID table, D-020 gates, UDS tables)
    ../external/vehicle-defs/gen/c/rt_core/vehicle_cl250.c
    ../external/vehicle-defs/gen/c/rt_core/vehicle_cl250_derived.c
    ../external/vehicle-defs/gen/c/rt_core/platform_uds.c
    ../external/vehicle-defs/gen/c/rt_core/platform.c
    ../external/vehicle-defs/gen/c/rt_core/platform_e2e.c
    ../external/vehicle-defs/gen/c/rt_core/vehicle_e2e.c
)

# DID 0xF189 (SW version) reports the CMake project version of the repo (D-036), read from the root
# CMakeLists.txt so the image and the host build agree; the lean core uses sinf/cosf/sqrtf with IEEE
# semantics (never -ffast-math) and no errno side effect.
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/../CMakeLists.txt RT_CORE_PROJECT_LINE REGEX "^project\\(vehicle_rt_core VERSION [0-9.]+")
string(REGEX MATCH "VERSION ([0-9.]+)" RT_CORE_VERSION_MATCH "${RT_CORE_PROJECT_LINE}")
set(RT_CORE_VERSION "${CMAKE_MATCH_1}")
if(NOT RT_CORE_VERSION)
    message(FATAL_ERROR "cannot read the project version from ../CMakeLists.txt")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE VEHICLE_RTCORE_VERSION="${RT_CORE_VERSION}")
# lean_core.c defines its own finite(): build it as strict C11 (the image defaults to gnu11, whose math.h declares finite()).
set_source_files_properties(../src/features/cornering/lean_core.c PROPERTIES COMPILE_OPTIONS "-fno-math-errno;-std=c11")
# The derived cores refuse to build without -fno-math-errno (the host libraries set it too).
get_target_property(RT_CORE_ALL_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
list(FILTER RT_CORE_ALL_SOURCES INCLUDE REGEX "src/features/derived/.*\\.c$")
set_source_files_properties(${RT_CORE_ALL_SOURCES} PROPERTIES COMPILE_OPTIONS "-fno-math-errno;-std=c11")

# T13b: FDCAN internal-loopback bring-up test (User/can_selftest.c, main.c USER CODE 2). Off by
# default; configure with -DRTCORE_FDCAN_LOOPBACK_TEST=ON (tests/bench/fdcan_loopback.md).
option(RTCORE_FDCAN_LOOPBACK_TEST "Run the FDCAN2 internal-loopback self-test at boot" OFF)
option(RTCORE_BOOT_START_FDCAN "Start the FDCAN controllers at boot (User/rt_tasks.c, after the filters)" OFF)
if(RTCORE_FDCAN_LOOPBACK_TEST AND RTCORE_BOOT_START_FDCAN)
    message(FATAL_ERROR "RTCORE_FDCAN_LOOPBACK_TEST and RTCORE_BOOT_START_FDCAN are exclusive")
endif()
if(RTCORE_BOOT_START_FDCAN)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RTCORE_BOOT_START_FDCAN)
endif()
# D-154: the ride log on the microSD card (SDMMC1, FatFs) with its task. Off until the bench has
# checked the card driver: without it the store refuses every open and no log task exists.
option(RTCORE_LOG_CARD "Ride log on the microSD card: log task, FatFs and the SDMMC1 driver" OFF)
if(RTCORE_LOG_CARD)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User/sd_block_sdmmc.c
        ../src/hal/fatfs/log_store_fatfs.c
        ../src/hal/fatfs/diskio_sd.c
        ../third_party/fatfs/ff.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src/hal/fatfs ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/fatfs)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RTCORE_LOG_CARD)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/log_store_unbound.c)
endif()
# The HAL's card waits last 49 days by default: 1 s, in ms and in card clocks (20 MHz).
target_compile_definitions(stm32cubemx INTERFACE SDMMC_SWDATATIMEOUT=1000U SDMMC_DATATIMEOUT=20000000U)

# T88 slice 2 (D-156): the vibration and spark task with the ADXL345 SPI port and the spark capture stub.
# Off until the bench has checked the sensors (tests/bench/vibration_spark.md); without it no vibration task
# exists and none of these files is built.
option(RTCORE_VIB "Vibration and spark features: vibration task, ADXL345 on SPI1, spark capture stub" OFF)
if(RTCORE_VIB)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User/adxl345_spi.c
        User/spark_capture_tim.c
        ../src/services/vib_io.c
        ../src/features/vibration/vib_task.c
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RTCORE_VIB)
endif()

if(RTCORE_FDCAN_LOOPBACK_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/can_selftest.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RTCORE_FDCAN_LOOPBACK_TEST)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    User
    # Pure HAL-free headers shared with the host tests (hal/can_timing.h, hal/reset_cause.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    # Generated bus constants (VEHICLE_CL250_BITRATE, PLATFORM_BITRATE); the submodule is pinned by the repo
    ${CMAKE_CURRENT_SOURCE_DIR}/../external/vehicle-defs/gen/c/rt_core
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


# T77: fail if the linked image contains a heap (malloc/free/_sbrk). `cmake --build <dir> --target
# check_image_heap`; CI runs tools/check_image_heap.py on the same ELF.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_custom_target(check_image_heap
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/check_image_heap.py
                --nm ${TOOLCHAIN_PREFIX}nm $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        DEPENDS ${CMAKE_PROJECT_NAME}
        COMMENT "Checking the image for malloc/_sbrk/pvPortMalloc"
        VERBATIM)

    # T13a: the .dma_buffer section, the MPU region constants and the image agree (header, linker
    # fragment, nm/objdump of the ELF).
    add_custom_target(check_dma_region
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/check_dma_region.py
                --nm ${TOOLCHAIN_PREFIX}nm --objdump ${TOOLCHAIN_PREFIX}objdump
                $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        DEPENDS ${CMAKE_PROJECT_NAME}
        COMMENT "Checking the DMA buffer section against the MPU region"
        VERBATIM)

    # T13a (safety review MAJOR-1): the ECC zeroing in dma_region_init() is 32-bit stores, never memset.
    add_custom_target(check_dma_init
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/check_dma_init.py
                --objdump ${TOOLCHAIN_PREFIX}objdump $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        DEPENDS ${CMAKE_PROJECT_NAME}
        COMMENT "Checking the boot-time RAM clears for whole-word ECC stores"
        VERBATIM)
endif()
