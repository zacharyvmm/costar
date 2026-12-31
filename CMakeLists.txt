cmake_minimum_required(VERSION 3.28)
project(costar VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(COSTAR_BUILD_TESTS "Build costar's tests and test firmware" ${PROJECT_IS_TOP_LEVEL})

include(CMakeDependentOption)
include(FetchContent)
include(GNUInstallDirs)
include(cmake/CostarFirmware.cmake)
include(cmake/CostarScenarios.cmake)

# ── Dependencies ──────────────────────────────────────────────────────

find_package(Boost 1.83 CONFIG QUIET COMPONENTS context)
if(NOT Boost_FOUND)
  message(STATUS "Boost.Context not found; fetching Boost 1.90 (builds only Boost.Context)")
  set(BOOST_INCLUDE_LIBRARIES context)
  FetchContent_Declare(Boost
    URL https://github.com/boostorg/boost/releases/download/boost-1.90.0/boost-1.90.0-cmake.tar.xz
    URL_HASH SHA256=aca59f889f0f32028ad88ba6764582b63c916ce5f77b31289ad19421a96c555f
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    EXCLUDE_FROM_ALL)
  FetchContent_MakeAvailable(Boost)
endif()

FetchContent_Declare(tomlplusplus
  URL https://github.com/marzer/tomlplusplus/archive/refs/tags/v3.4.0.tar.gz
  URL_HASH SHA256=8517f65938a4faae9ccf8ebb36631a38c1cadfb5efa85d9a72e15b9e97d25155
  DOWNLOAD_EXTRACT_TIMESTAMP ON
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(tomlplusplus)

# ── Engine ────────────────────────────────────────────────────────────

add_library(costar
  src/costar/abi.cpp
  src/costar/can_bus.cpp
  src/costar/cli.cpp
  src/costar/cli_firmware.cpp
  src/costar/cli_report.cpp
  src/costar/cli_run.cpp
  src/costar/csv.cpp
  src/costar/debug.cpp
  src/costar/debug_types.cpp
  src/costar/devices.cpp
  src/costar/diff.cpp
  src/costar/events.cpp
  src/costar/fiber_cpu.cpp
  src/costar/host.cpp
  src/costar/image.cpp
  src/costar/image_symbols.cpp
  src/costar/gpio_wires.cpp
  src/costar/lin.cpp
  src/costar/lookahead.cpp
  src/costar/machine.cpp
  src/costar/models.cpp
  src/costar/part_file.cpp
  src/costar/part_model.cpp
  src/costar/part_script.cpp
  src/costar/pcap.cpp
  src/costar/radio.cpp
  src/costar/fingerprint.cpp
  src/costar/saved_state.cpp
  src/costar/scenario.cpp
  src/costar/session.cpp
  src/costar/session_engine.cpp
  src/costar/target/arm/cache_check.cpp
  src/costar/target/arm/cortex_m.cpp
  src/costar/target/arm/decode.cpp
  src/costar/target/arm/exceptions.cpp
  src/costar/target/arm/follower.cpp
  src/costar/target/arm/fp.cpp
  src/costar/target/arm/interpreter.cpp
  src/costar/target/arm/loops.cpp
  src/costar/target/arm/memory.cpp
  src/costar/target/arm/semihosting.cpp
  src/costar/target/arm/stellaris.cpp
  src/costar/target/arm/system_registers.cpp
  src/costar/target/arm/systick.cpp
  src/costar/target/board_file.cpp
  src/costar/target/bus.cpp
  src/costar/target/catalog.cpp
  src/costar/target/cores.cpp
  src/costar/target/coverage.cpp
  src/costar/target/elf.cpp
  src/costar/target/gdb.cpp
  src/costar/target/gdb_server.cpp
  src/costar/target/history.cpp
  src/costar/target/image_file.cpp
  src/costar/target/line_table.cpp
  src/costar/target/loops.cpp
  src/costar/target/riscv/boards.cpp
  src/costar/target/riscv/andes.cpp
  src/costar/target/riscv/clic.cpp
  src/costar/target/riscv/code_cache.cpp
  src/costar/target/riscv/coregpio.cpp
  src/costar/target/riscv/coretimer.cpp
  src/costar/target/riscv/coreuart.cpp
  src/costar/target/riscv/csrs.cpp
  src/costar/target/riscv/decode.cpp
  src/costar/target/riscv/follower.cpp
  src/costar/target/riscv/hart.cpp
  src/costar/target/riscv/hazard3_irqs.cpp
  src/costar/target/riscv/interrupts.cpp
  src/costar/target/riscv/isa.cpp
  src/costar/target/riscv/litex.cpp
  src/costar/target/riscv/loops.cpp
  src/costar/target/riscv/peripherals.cpp
  src/costar/target/riscv/pmp.cpp
  src/costar/target/riscv/semihosting.cpp
  src/costar/target/riscv/sifive.cpp
  src/costar/target/riscv/sifive_serial.cpp
  src/costar/target/riscv/uart.cpp
  src/costar/target/nrf/clock.cpp
  src/costar/target/nrf/comp.cpp
  src/costar/target/nrf/crypto.cpp
  src/costar/target/nrf/gpio.cpp
  src/costar/target/nrf/model.cpp
  src/costar/target/nrf/nvmc.cpp
  src/costar/target/nrf/ppi.cpp
  src/costar/target/nrf/pwm.cpp
  src/costar/target/nrf/qspi.cpp
  src/costar/target/nrf/radio.cpp
  src/costar/target/nrf/rtc.cpp
  src/costar/target/nrf/saadc.cpp
  src/costar/target/nrf/serial.cpp
  src/costar/target/nrf/small.cpp
  src/costar/target/nrf/timer.cpp
  src/costar/target/nrf/types.cpp
  src/costar/target/nrf/uart.cpp
  src/costar/target/nrf/usbd.cpp
  src/costar/target/rp2040/adc.cpp
  src/costar/target/rp2040/clocks.cpp
  src/costar/target/rp2040/dma.cpp
  src/costar/target/rp2040/i2c.cpp
  src/costar/target/rp2040/model.cpp
  src/costar/target/rp2040/pins.cpp
  src/costar/target/rp2040/pio.cpp
  src/costar/target/rp2040/pwm.cpp
  src/costar/target/rp2040/resets.cpp
  src/costar/target/rp2040/rom.cpp
  src/costar/target/rp2040/sio.cpp
  src/costar/target/rp2040/small.cpp
  src/costar/target/rp2040/spi.cpp
  src/costar/target/rp2040/ssi.cpp
  src/costar/target/rp2040/timer.cpp
  src/costar/target/rp2040/types.cpp
  src/costar/target/rp2040/uart.cpp
  src/costar/target/stm32/adc.cpp
  src/costar/target/stm32/adc_v3.cpp
  src/costar/target/stm32/can.cpp
  src/costar/target/stm32/comp.cpp
  src/costar/target/stm32/crs.cpp
  src/costar/target/stm32/cryp.cpp
  src/costar/target/stm32/cryp_aes.cpp
  src/costar/target/stm32/dac.cpp
  src/costar/target/stm32/dma.cpp
  src/costar/target/stm32/dma_v1.cpp
  src/costar/target/stm32/eth.cpp
  src/costar/target/stm32/eth_frame.cpp
  src/costar/target/stm32/eth_v2.cpp
  src/costar/target/stm32/exti.cpp
  src/costar/target/stm32/exti_v2.cpp
  src/costar/target/stm32/f746_dma2d.cpp
  src/costar/target/stm32/f746_fmc.cpp
  src/costar/target/stm32/f746_ltdc.cpp
  src/costar/target/stm32/f746_receivers.cpp
  src/costar/target/stm32/fdcan.cpp
  src/costar/target/stm32/flash_f1.cpp
  src/costar/target/stm32/flash_f4.cpp
  src/costar/target/stm32/flash_h7.cpp
  src/costar/target/stm32/flash_l0.cpp
  src/costar/target/stm32/flash_l4.cpp
  src/costar/target/stm32/gpio.cpp
  src/costar/target/stm32/gpio_f1.cpp
  src/costar/target/stm32/hsem.cpp
  src/costar/target/stm32/ipcc.cpp
  src/costar/target/stm32/i2c.cpp
  src/costar/target/stm32/i2c_v2.cpp
  src/costar/target/stm32/lptim.cpp
  src/costar/target/stm32/mdma.cpp
  src/costar/target/stm32/model.cpp
  src/costar/target/stm32/pwr.cpp
  src/costar/target/stm32/pwr_h7.cpp
  src/costar/target/stm32/pwr_l4.cpp
  src/costar/target/stm32/pwr_sleep.cpp
  src/costar/target/stm32/pwr_v1.cpp
  src/costar/target/stm32/quadspi.cpp
  src/costar/target/stm32/rcc.cpp
  src/costar/target/stm32/rcc_base.cpp
  src/costar/target/stm32/rcc_f1.cpp
  src/costar/target/stm32/rcc_f4.cpp
  src/costar/target/stm32/rcc_g0.cpp
  src/costar/target/stm32/rcc_h7.cpp
  src/costar/target/stm32/rcc_l0.cpp
  src/costar/target/stm32/rcc_l4.cpp
  src/costar/target/stm32/rtc.cpp
  src/costar/target/stm32/rtc_f1.cpp
  src/costar/target/stm32/rtc_v3.cpp
  src/costar/target/stm32/sd_card.cpp
  src/costar/target/stm32/sdio.cpp
  src/costar/target/stm32/small.cpp
  src/costar/target/stm32/spi.cpp
  src/costar/target/stm32/spi_bus.cpp
  src/costar/target/stm32/spi_v2.cpp
  src/costar/target/stm32/spi_v3.cpp
  src/costar/target/stm32/syscfg_f7.cpp
  src/costar/target/stm32/syscfg_v2.cpp
  src/costar/target/stm32/tim.cpp
  src/costar/target/stm32/types.cpp
  src/costar/target/stm32/otg.cpp
  src/costar/target/stm32/usb_fs.cpp
  src/costar/target/stm32/usart.cpp
  src/costar/target/stm32/usart_v2.cpp
  src/costar/target/stm32/watchdog.cpp
  src/costar/target/semihosting_memory.cpp
  src/costar/target/sharing.cpp
  src/costar/target/calls.cpp
  src/costar/target/hooks.cpp
  src/costar/target/interrupt_names.cpp
  src/costar/target/profile.cpp
  src/costar/target/threads.cpp
  src/costar/target/stub.cpp
  src/costar/target/svd.cpp
  src/costar/target/system.cpp
  src/costar/target/target_cpu.cpp
  src/costar/target/unmodelled.cpp
  src/costar/target/translate/arm_frontend.cpp
  src/costar/target/translate/cache.cpp
  src/costar/target/translate/compiler.cpp
  src/costar/target/translate/digest.cpp
  src/costar/target/translate/program.cpp
  src/costar/target/translate/riscv_frontend.cpp
  src/costar/target/translate/tier.cpp
  src/costar/target/translate/translation.cpp
  src/costar/trace.cpp
  src/costar/usb_host.cpp
  src/costar/wires.cpp
  src/costar/world.cpp
  src/costar/world_debug.cpp)
# What depends on the operating system.
if(WIN32)
  target_sources(costar PRIVATE src/costar/cli_process_windows.cpp src/costar/forked_engine_none.cpp
                                src/costar/host_windows.cpp src/costar/image_symbols_windows.cpp
                                src/costar/os_windows.cpp src/costar/terminal_windows.cpp
                                src/costar/target/translate/host_windows.cpp)
  # windows.h otherwise defines min, max and interface as macros, which costar's headers use as names.
  target_compile_definitions(costar PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
  target_link_libraries(costar PUBLIC ws2_32)
else()
  target_sources(costar PRIVATE src/costar/cli_process_posix.cpp src/costar/host_posix.cpp src/costar/os_posix.cpp
                                src/costar/terminal_posix.cpp src/costar/target/translate/host_posix.cpp)
  if(APPLE)
    target_sources(costar PRIVATE src/costar/forked_engine_none.cpp src/costar/host_macos.cpp
                                  src/costar/image_symbols_macos.cpp src/costar/os_macos.cpp)
  else()
    target_sources(costar PRIVATE src/costar/forked_engine_linux.cpp src/costar/host_linux.cpp
                                  src/costar/image_symbols_linux.cpp src/costar/os_linux.cpp)
  endif()
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(costar PRIVATE src/costar/qemu/board.cpp src/costar/qemu/guest_cpu.cpp src/costar/qemu/process.cpp)
else()
  target_sources(costar PRIVATE src/costar/qemu/guest_cpu_elsewhere.cpp)
endif()
# Translated firmware is compiled with these headers, wherever costar runs.
set(translated_with costar/uint128.hpp costar/target/host_fma.hpp costar/target/riscv/isa.hpp costar/target/riscv/decode.hpp costar/target/riscv/softfloat.hpp
                    costar/target/riscv/ops.hpp costar/target/translate/runtime.hpp costar/target/translate/riscv_code.hpp
                    costar/target/arm/decode.hpp costar/target/arm/state.hpp costar/target/arm/fp.hpp costar/target/arm/fp.cpp
                    costar/target/arm/ops.hpp costar/target/translate/arm_code.hpp)
set(translated_by costar/target/riscv/decode.cpp costar/target/translate/riscv_frontend.cpp costar/target/arm/decode.cpp
                  costar/target/translate/arm_frontend.cpp costar/target/translate/program.cpp costar/target/loops.cpp
                  costar/target/arm/follower.cpp costar/target/riscv/follower.cpp)
set(embedded_headers ${CMAKE_CURRENT_BINARY_DIR}/costar_translate_headers.cpp)
list(TRANSFORM translated_with PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/src/ OUTPUT_VARIABLE translated_with_files)
list(TRANSFORM translated_by PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/src/ OUTPUT_VARIABLE translated_by_files)
add_custom_command(OUTPUT ${embedded_headers}
  COMMAND ${CMAKE_COMMAND} "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/src" "-DOUTPUT=${embedded_headers}"
          "-DHEADERS=${translated_with}" "-DSOURCES=${translated_by}"
          -P ${CMAKE_CURRENT_SOURCE_DIR}/src/costar/target/translate/embed.cmake
  DEPENDS src/costar/target/translate/embed.cmake ${translated_with_files} ${translated_by_files}
  VERBATIM)
target_sources(costar PRIVATE ${embedded_headers})
target_include_directories(costar PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
find_package(Threads REQUIRED)
target_link_libraries(costar PUBLIC Boost::context Threads::Threads ${CMAKE_DL_LIBS}
                             PRIVATE $<BUILD_INTERFACE:tomlplusplus::tomlplusplus>)
# Its headers are C++20: so must be its users.
target_compile_features(costar PUBLIC cxx_std_20)
target_compile_options(costar PRIVATE -Wall -Wextra)
# Debug information for the engine's types (World, Machine, Cpu, threads)
# in every build, for tools/gdb/costar.py: debug.cpp describes them, and
# fiber_cpu.cpp the classes it defines or has the vtables of.  It changes no
# code.  Clang leaves out types it expects other files to describe, unless told
# not to.
set_source_files_properties(src/costar/debug.cpp src/costar/fiber_cpu.cpp
  PROPERTIES COMPILE_OPTIONS "-g;$<$<CXX_COMPILER_ID:Clang,AppleClang>:-fstandalone-debug>")
costar_optimize_by_default(costar -O3)  # as in a Release build
costar_same_arithmetic_everywhere(costar)
# Where an uninstalled costar finds its boards.
set_source_files_properties(src/costar/target/board_file.cpp PROPERTIES
                            COMPILE_DEFINITIONS COSTAR_BOARDS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/boards")
set_source_files_properties(src/costar/part_file.cpp PROPERTIES
                            COMPILE_DEFINITIONS COSTAR_PARTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/parts")
set_source_files_properties(src/costar/saved_state.cpp PROPERTIES COMPILE_DEFINITIONS COSTAR_VERSION="${PROJECT_VERSION}")
costar_instrument(costar)

# ── The QEMU plugin ───────────────────────────────────────────────────
#
# What holds QEMU's machines to costar's virtual time (ARCHITECTURE.md §17).
# QEMU loads it; nothing here links it.  It calls QEMU's internal functions,
# so it alone is under QEMU's licence, GPL-2.0-or-later.

cmake_dependent_option(COSTAR_QEMU_PLUGIN "Build the GPL-2.0-or-later plugin that machines emulated by QEMU need" ON
                       [[CMAKE_SYSTEM_NAME STREQUAL "Linux"]] OFF)
set(qemu_plugin_name costar-qemu-clock.so)
set(qemu_plugin_built "")
if(COSTAR_QEMU_PLUGIN)
  add_library(costar_qemu_clock MODULE src/costar/qemu/plugin/costar_qemu_clock.c)
  set_target_properties(costar_qemu_clock PROPERTIES PREFIX "" SUFFIX "" OUTPUT_NAME ${qemu_plugin_name}
                        C_VISIBILITY_PRESET hidden)
  target_compile_options(costar_qemu_clock PRIVATE -Wall -Wextra)
  if(CMAKE_SIZEOF_VOID_P EQUAL 4)  # QEMU is the host's
    target_compile_options(costar_qemu_clock PRIVATE -m64)
    target_link_options(costar_qemu_clock PRIVATE -m64)
  endif()
  target_link_libraries(costar_qemu_clock PRIVATE ${CMAKE_DL_LIBS})
  set(qemu_plugin_built $<TARGET_FILE:costar_qemu_clock>)
endif()
set_source_files_properties(src/costar/qemu/board.cpp PROPERTIES COMPILE_DEFINITIONS
  "COSTAR_QEMU_PLUGIN_NAME=\"${qemu_plugin_name}\";COSTAR_QEMU_PLUGIN_DIR=\"${CMAKE_INSTALL_LIBDIR}/costar\";COSTAR_QEMU_PLUGIN_BUILT=\"${qemu_plugin_built}\"")

# ── The costar command ────────────────────────────────────────────────

add_executable(costar-cli apps/costar/main.cpp apps/costar/thermal_plant.cpp)
target_link_libraries(costar-cli PRIVATE costar)
set_target_properties(costar-cli PROPERTIES OUTPUT_NAME costar)
costar_optimize_by_default(costar-cli)
costar_same_arithmetic_everywhere(costar-cli)
costar_instrument(costar-cli)
# Loading a shared libstdc++ takes a third of the time that a short run does.
# Some distributions package the static one apart; sanitizers need the shared one.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT COSTAR_SANITIZE)
  include(CheckLinkerFlag)
  check_linker_flag(CXX "-static-libstdc++;-static-libgcc" COSTAR_HAS_STATIC_LIBSTDCXX)
  if(COSTAR_HAS_STATIC_LIBSTDCXX)
    target_link_options(costar-cli PRIVATE -static-libstdc++ -static-libgcc)
  endif()
endif()

# ── The gRPC server (optional) ────────────────────────────────────────

option(COSTAR_BUILD_GRPC "Build costar-grpc (needs gRPC and protobuf)" OFF)
if(COSTAR_BUILD_GRPC)
  find_package(gRPC CONFIG REQUIRED)
  set(proto_dir ${CMAKE_CURRENT_SOURCE_DIR}/proto)
  set(proto_out ${CMAKE_CURRENT_BINARY_DIR}/proto)
  set(proto_sources
    ${proto_out}/costar/v1/costar.pb.cc ${proto_out}/costar/v1/costar.pb.h
    ${proto_out}/costar/v1/costar.grpc.pb.cc ${proto_out}/costar/v1/costar.grpc.pb.h)
  add_custom_command(
    OUTPUT ${proto_sources}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${proto_out}
    COMMAND protobuf::protoc --proto_path=${proto_dir} --cpp_out=${proto_out} --grpc_out=${proto_out}
            --plugin=protoc-gen-grpc=$<TARGET_FILE:gRPC::grpc_cpp_plugin>
            ${proto_dir}/costar/v1/costar.proto
    DEPENDS ${proto_dir}/costar/v1/costar.proto
    COMMENT "Generating the costar.v1 protobuf and gRPC code")

  add_library(costar_grpc src/costar_grpc/server.cpp ${proto_sources})
  target_include_directories(costar_grpc PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<BUILD_INTERFACE:${proto_out}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
  target_link_libraries(costar_grpc PUBLIC costar gRPC::grpc++ protobuf::libprotobuf)

  add_executable(costar-grpc apps/costar-grpc/main.cpp apps/costar/thermal_plant.cpp)
  target_link_libraries(costar-grpc PRIVATE costar_grpc)
  costar_optimize_by_default(costar_grpc)
  costar_instrument(costar_grpc)
  costar_optimize_by_default(costar-grpc)
  costar_same_arithmetic_everywhere(costar-grpc)
  costar_instrument(costar-grpc)
endif()

# ── Installing ────────────────────────────────────────────────────────
#
# find_package(costar) then gives costar::costar (the engine), the costar
# command (costar::costar-cli), and the CMake functions:
# costar_add_freertos_image(), costar_add_threadx_image(),
# costar_add_bare_image(), costar_add_zephyr_image(),
# costar_add_scenario_tests(), costar_instrument().  What the image functions
# build from (ports, costar.h, the FreeRTOS kernel, and ThreadX if the build
# has it: its test firmware needs it) is installed in share/costar, in the
# same layout as this tree.
#
# Built with gRPC, find_package(costar COMPONENTS grpc) also gives
# costar::costar_grpc and costar::costar-grpc.  Only that component needs
# gRPC, so projects that don't ask for it (most users of the release
# tarball, which has it) don't need gRPC installed.

# The installed engine needs Boost.Context from the system; a fetched one
# can't be exported with it.
cmake_dependent_option(COSTAR_INSTALL "Generate install rules" ON "Boost_FOUND" OFF)
if(COSTAR_INSTALL)
  include(CMakePackageConfigHelpers)
  set(data_dir ${CMAKE_INSTALL_DATADIR}/costar)
  set(config_dir ${CMAKE_INSTALL_LIBDIR}/cmake/costar)

  install(TARGETS costar costar-cli EXPORT costarTargets)
  if(COSTAR_QEMU_PLUGIN)
    install(TARGETS costar_qemu_clock LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/costar)
    # Under the GPL: whoever gets it gets its licence and its source too.
    install(FILES LICENSES/GPL-2.0-or-later.txt DESTINATION ${data_dir}/LICENSES)
    install(FILES src/costar/qemu/protocol.h DESTINATION ${data_dir}/src/costar/qemu)
    install(FILES src/costar/qemu/plugin/costar_qemu_clock.c DESTINATION ${data_dir}/src/costar/qemu/plugin)
  endif()
  install(FILES include/costar.h include/costar_host.h include/costar_i2c.h include/costar_spi.h
                include/costar_can.h include/costar_uart.h include/costar_gpio.h
                DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(DIRECTORY src/costar DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.hpp"
          PATTERN "cli_*.hpp" EXCLUDE)  # the costar command's internals
  if(TARGET costar_grpc)
    install(TARGETS costar_grpc costar-grpc EXPORT costarGrpcTargets)
    install(DIRECTORY src/costar_grpc DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.hpp")
    install(DIRECTORY ${proto_out}/costar DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.h")
  endif()
  install(EXPORT costarTargets NAMESPACE costar:: DESTINATION ${config_dir})
  if(TARGET costar_grpc)
    install(EXPORT costarGrpcTargets NAMESPACE costar:: DESTINATION ${config_dir})
  endif()

  install(FILES LICENSE THIRD_PARTY_LICENSES.md DESTINATION ${CMAKE_INSTALL_DOCDIR})
  install(DIRECTORY boards parts cmake include ports tools/gdb DESTINATION ${data_dir})
  install(DIRECTORY tools/boards DESTINATION ${data_dir}/tools)
  set(kernel ${COSTAR_FREERTOS_KERNEL_DIR})
  install(DIRECTORY ${kernel}/include DESTINATION ${data_dir}/third_party/FreeRTOS-Kernel)
  install(DIRECTORY ${kernel}/portable/MemMang DESTINATION ${data_dir}/third_party/FreeRTOS-Kernel/portable)
  install(FILES ${kernel}/tasks.c ${kernel}/queue.c ${kernel}/list.c ${kernel}/timers.c ${kernel}/event_groups.c
                ${kernel}/stream_buffer.c ${kernel}/LICENSE.md
          DESTINATION ${data_dir}/third_party/FreeRTOS-Kernel)
  if(COSTAR_BUILD_TESTS)
    _costar_threadx_source(threadx)
    install(DIRECTORY ${threadx}/common/inc ${threadx}/common/src
            DESTINATION ${data_dir}/third_party/threadx/common)
    install(FILES ${threadx}/LICENSE.txt DESTINATION ${data_dir}/third_party/threadx)
  endif()

  set(COSTAR_WITH_GRPC ${COSTAR_BUILD_GRPC})
  configure_package_config_file(cmake/costarConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/costarConfig.cmake
    INSTALL_DESTINATION ${config_dir}
    PATH_VARS data_dir)
  write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/costarConfigVersion.cmake
    COMPATIBILITY SameMinorVersion)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/costarConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/costarConfigVersion.cmake
          DESTINATION ${config_dir})
endif()

# ── Tests ─────────────────────────────────────────────────────────────

if(COSTAR_BUILD_TESTS)
  enable_testing()
  add_subdirectory(firmware)
  add_subdirectory(tests)
  if(TARGET costar-grpc)
    add_subdirectory(python)
  endif()
endif()
