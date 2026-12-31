# Target binaries on costar: cores, buses, peripherals and boards; and beside
# an image built for the host.
add_executable(costar_target_tests ../main.cpp
  andes_test.cpp
  arm/conformance_test.cpp
  arm/core_test.cpp
  arm/debug_test.cpp
  arm/freertos_test.cpp
  arm/translate_test.cpp
  board_file_test.cpp
  coregpio_test.cpp
  cores_test.cpp
  coreuart_test.cpp
  bus_test.cpp
  calls_test.cpp
  coverage_test.cpp
  debug_types_test.cpp
  elf_test.cpp
  gdb_test.cpp
  image_file_test.cpp hooks_test.cpp profile_test.cpp unmodelled_test.cpp
  links_test.cpp
  litex_test.cpp
  usb_test.cpp
  lookahead_test.cpp
  loops_test.cpp
  polls_test.cpp
  i2c_let_go_test.cpp
  nrf_core_test.cpp
  nrf_serial_test.cpp
  nrf_analog_test.cpp
  nrf_radio_test.cpp
  nrf_world_test.cpp
  riscv_arithmetic_test.cpp
  riscv_core_test.cpp
  riscv_interrupts_test.cpp
  riscv_peripherals_test.cpp
  riscv_replay_test.cpp
  riscv_vendor_test.cpp
  rp2040_test.cpp
  rp2040_world_test.cpp
  serial_world_test.cpp
  session_stops_test.cpp
  session_test.cpp
  spoilt_messages_test.cpp
  stm32_bus_test.cpp
  stm32_comp_test.cpp
  stm32_core_test.cpp
  stm32_cryp_test.cpp
  stm32_f1_test.cpp
  stm32_f746_test.cpp
  stm32_f7_h7_test.cpp
  stm32_h7_flow_test.cpp
  stm32_ipcc_test.cpp
  stm32_events_test.cpp
  stm32_families_test.cpp
  stm32_models_test.cpp
  stm32_clocks_test.cpp
  stm32_flash_test.cpp
  stm32_modes_test.cpp
  stm32_newer_parts_test.cpp
  stm32_storage_net_test.cpp
  stm32_timer_test.cpp
  stm32_usb_fs_test.cpp
  stm32_v2_test.cpp
  stm32_world_test.cpp
  system_test.cpp
  translate_test.cpp
  world_debug_test.cpp
  world_test.cpp)
target_link_libraries(costar_target_tests PRIVATE costar doctest::doctest)
target_include_directories(costar_target_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(costar_target_tests PRIVATE
  COSTAR_TARGET_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}" ARM_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/arm/data"
  COSTAR_BOARDS_DIR="${PROJECT_SOURCE_DIR}/boards" ECHO_IMAGE="$<TARGET_FILE:freertos_echo>"
  COSTAR_TARGET_TEST_CACHE="${CMAKE_CURRENT_BINARY_DIR}/translations")
add_dependencies(costar_target_tests freertos_echo)
set_source_files_properties(riscv_arithmetic_test.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-frounding-math")
costar_instrument(costar_target_tests)
costar_optimize_by_default(costar_target_tests)  # its copies of inline functions may be the engine's too
# The longest cases, which take minutes in a coverage or sanitizer build, are tests of their own that run beside the
# rest.  Each has the cases of its pattern that none before it has, and costar_target_tests all others.
# The limit is long, as coverage's atomic counters are several times slower on some of CI's machines.
set(taken)
foreach(case IN ITEMS "freertos=arm: FreeRTOS keeps*" "instructions=arm: random instructions*"
                      "snapshots=arm: a snapshot at any time*" "worlds=random worlds run*" "cores=cores:*"
                      "rp2040_snapshots=rp2040: a snapshot at any time*" "rp2040=rp2040:*"
                      "translate_freertos=translate: FreeRTOS*" "translate_arm_random=translate: random Arm*"
                      "translate_arm=translate: *Arm*" "translate=translate:*"
                      "loops_registers=loops: registers stay*" "loops_registers_small=loops: registers of the small*"
                      "loops_registers_large=loops: registers of the large*" "loops_debugging=loops: breakpoints*"
                      "loops=loops:*" "polls=polls:*"
                      "two_boards=two boards:*" "stm32_clocks=stm32* clocks:*" "stm32_flash=stm32* flash:*" "stm32=stm32*")
  string(REGEX MATCH "^([a-z0-9_]+)=(.*)$" matched "${case}")
  add_test(NAME costar_target_tests_${CMAKE_MATCH_1} COMMAND costar_target_tests "-tc=${CMAKE_MATCH_2}" "-tce=${taken}")
  set_tests_properties(costar_target_tests_${CMAKE_MATCH_1} PROPERTIES TIMEOUT 1800)
  string(APPEND taken "${CMAKE_MATCH_2},")
endforeach()
add_test(NAME costar_target_tests COMMAND costar_target_tests "-tce=${taken}")
set_tests_properties(costar_target_tests PROPERTIES TIMEOUT 1800)
# Boards in scenarios, through the costar command.
costar_add_scenario_tests(target SCENARIOS scenarios
                          IMAGES ${CMAKE_CURRENT_SOURCE_DIR}/arm/data $<TARGET_FILE_DIR:freertos_echo>
                          ARTIFACTS ${PROJECT_BINARY_DIR}/scenario-artifacts)

# Runs one ELF file on one of costar's boards.
add_executable(costar_run_elf run_elf.cpp)
target_link_libraries(costar_run_elf PRIVATE costar)
target_include_directories(costar_run_elf PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(costar_run_elf PRIVATE ARM_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/arm/data" COSTAR_BOARDS_DIR="${PROJECT_SOURCE_DIR}/boards")
costar_instrument(costar_run_elf)

# The costar command, with RISC-V boards built in.
add_executable(costar_boards costar_boards.cpp)
target_link_libraries(costar_boards PRIVATE costar)
target_compile_definitions(costar_boards PRIVATE COSTAR_BOARDS_DIR="${PROJECT_SOURCE_DIR}/boards")
costar_instrument(costar_boards)

# With tools this machine may not have.  Without them a test isn't registered,
# or says that it is skipped.
find_package(Python3 COMPONENTS Interpreter)
find_program(COSTAR_RISCV_GCC NAMES riscv-none-elf-gcc riscv32-unknown-elf-gcc riscv64-unknown-elf-gcc
             DOC "Bare-metal RISC-V compiler, for test firmware")
find_program(COSTAR_RISCV_GDB NAMES riscv-none-elf-gdb riscv32-unknown-elf-gdb riscv64-unknown-elf-gdb gdb-multiarch
             DOC "GDB for RISC-V")
find_program(COSTAR_QEMU_RISCV32 qemu-system-riscv32 DOC "QEMU to compare the RISC-V core with")
find_program(COSTAR_SAIL_RISCV sail_riscv_sim DOC "Sail RISC-V model, the reference of riscv-arch-test")
set(COSTAR_RISCV_TESTS "" CACHE PATH "Checkout of riscv-software-src/riscv-tests, with its env submodule")
set(COSTAR_RISCV_ARCH_TEST "" CACHE PATH "Checkout of riscv-non-isa/riscv-arch-test, release 3")

# NAME SCRIPT ARGUMENTS...: one of the scripts here.  Exit status 77 is a skip.
function(costar_add_target_script name script)
  add_test(NAME ${name} COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/${script} --run $<TARGET_FILE:costar_run_elf> ${ARGN})
  set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 900 LABELS riscv)
endfunction()

set(kernel ${PROJECT_SOURCE_DIR}/third_party/FreeRTOS-Kernel)
if(COSTAR_RISCV_GCC AND EXISTS ${kernel}/portable/GCC/RISC-V/port.c)
  set(source ${CMAKE_CURRENT_SOURCE_DIR}/firmware/riscv_freertos)
  set(port ${kernel}/portable/GCC/RISC-V)
  set(freertos_elf ${CMAKE_CURRENT_BINARY_DIR}/riscv_freertos.elf)
  set(sources ${source}/start.S ${source}/main.c ${kernel}/tasks.c ${kernel}/queue.c ${kernel}/list.c ${kernel}/timers.c
      ${kernel}/portable/MemMang/heap_4.c ${port}/port.c ${port}/portASM.S)
  add_custom_command(OUTPUT ${freertos_elf}
    COMMAND ${COSTAR_RISCV_GCC} -march=rv32imac_zicsr_zifencei -mabi=ilp32 -O2 -g -Wall -Wextra -nostartfiles
            -T ${source}/link.ld -I${source} -I${kernel}/include -I${port}
            -I${port}/chip_specific_extensions/RISCV_MTIME_CLINT_no_extensions ${sources}
            -Wl,--no-warn-rwx-segments -o ${freertos_elf}
    DEPENDS ${sources} ${source}/link.ld ${source}/FreeRTOSConfig.h
    COMMENT "Building FreeRTOS for RISC-V with its upstream port" VERBATIM)
  add_custom_target(riscv_freertos ALL DEPENDS ${freertos_elf})
  add_test(NAME riscv_freertos COMMAND costar_run_elf --board qemu-virt ${freertos_elf})
  set_tests_properties(riscv_freertos PROPERTIES PASS_REGULAR_EXPRESSION "done at tick"
                       FAIL_REGULAR_EXPRESSION FAILED TIMEOUT 120 LABELS riscv)
  if(Python3_FOUND AND COSTAR_RISCV_GDB)
    costar_add_target_script(riscv_gdb riscv_gdb.py --gdb ${COSTAR_RISCV_GDB} --elf ${freertos_elf})
  endif()
  if(Python3_FOUND)
    string(REGEX REPLACE "gcc$" "addr2line" addr2line ${COSTAR_RISCV_GCC})
    costar_add_target_script(riscv_coverage riscv_coverage.py --addr2line ${addr2line} --elf ${freertos_elf}
                             --out ${CMAKE_CURRENT_BINARY_DIR}/coverage)
  endif()
endif()

find_program(COSTAR_ARM_GCC arm-none-eabi-gcc DOC "Bare-metal Arm compiler, for test firmware")
find_program(COSTAR_ARM_GDB NAMES arm-none-eabi-gdb gdb-multiarch DOC "GDB for Arm")
if(COSTAR_ARM_GCC AND Python3_FOUND AND EXISTS ${kernel}/portable/GCC/ARM_CM4F/port.c)
  # As arm/build.sh does it, but with debugging information.
  set(source ${CMAKE_CURRENT_SOURCE_DIR}/arm)
  set(port ${kernel}/portable/GCC/ARM_CM4F)
  set(freertos_elf ${CMAKE_CURRENT_BINARY_DIR}/arm_freertos.elf)
  set(sources ${source}/freertos/main.c ${kernel}/tasks.c ${kernel}/queue.c ${kernel}/list.c ${kernel}/timers.c
      ${kernel}/portable/MemMang/heap_4.c ${port}/port.c)
  add_custom_command(OUTPUT ${freertos_elf}
    COMMAND ${COSTAR_ARM_GCC} -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O1 -g -ffunction-sections
            -fno-common -Wall -Wextra -nostartfiles --specs=nano.specs -I${source}/freertos -I${kernel}/include -I${port}
            -T ${source}/programs/program.ld ${sources}
            -Wl,--defsym,CODE=0,--defsym,RAM=0x20000000,--build-id=none,-n,--gc-sections,--no-warn-rwx-segments
            -o ${freertos_elf}
    DEPENDS ${sources} ${source}/programs/program.ld ${source}/programs/start.h ${source}/freertos/FreeRTOSConfig.h
    COMMENT "Building FreeRTOS for the Cortex-M4F with its upstream port" VERBATIM)
  add_custom_target(arm_freertos ALL DEPENDS ${freertos_elf})
  string(REGEX REPLACE "gcc$" "addr2line" addr2line ${COSTAR_ARM_GCC})
  costar_add_target_script(arm_coverage arm_coverage.py --addr2line ${addr2line} --elf ${freertos_elf}
                           --out ${CMAKE_CURRENT_BINARY_DIR}/arm_coverage)
  add_test(NAME cli_tools_arm_threads
           COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/cli_tools.py --costar $<TARGET_FILE:costar-cli>
                   --data ${CMAKE_CURRENT_BINARY_DIR} --out ${CMAKE_CURRENT_BINARY_DIR}/cli_tools arm_threads)
  set_tests_properties(arm_coverage cli_tools_arm_threads PROPERTIES LABELS arm)
  if(COSTAR_ARM_GDB)
    costar_add_target_script(arm_gdb arm_gdb.py --gdb ${COSTAR_ARM_GDB} --elf ${freertos_elf})
    set_tests_properties(arm_gdb PROPERTIES LABELS arm)
  endif()
endif()

if(COSTAR_ARM_GCC AND Python3_FOUND)
  # arm/data/stm32_boots.elf again, with debugging information.
  set(source ${CMAKE_CURRENT_SOURCE_DIR}/arm/programs)
  set(boots_dir ${CMAKE_CURRENT_BINARY_DIR}/arm_boots)
  file(MAKE_DIRECTORY ${boots_dir})
  add_custom_command(OUTPUT ${boots_dir}/stm32_boots.elf
    COMMAND ${COSTAR_ARM_GCC} -mcpu=cortex-m4 -mthumb -O1 -g -fno-inline -ffreestanding -fno-common -nostdlib -Wall -Wextra
            -T ${source}/program.ld ${source}/stm32_boots.c
            -Wl,--defsym,CODE=0x08000000,--defsym,RAM=0x20000000,--build-id=none,-n,--no-warn-rwx-segments
            -o ${boots_dir}/stm32_boots.elf
    DEPENDS ${source}/stm32_boots.c ${source}/program.ld
    COMMENT "Building firmware for the NUCLEO-F401RE" VERBATIM)
  add_custom_target(arm_boots ALL DEPENDS ${boots_dir}/stm32_boots.elf)
  foreach(tool arm arm_hooks arm_gdb)
    set(with_gdb "")
    if(COSTAR_ARM_GDB)
      set(with_gdb --gdb ${COSTAR_ARM_GDB})
    elseif(tool STREQUAL arm_gdb)
      continue()
    endif()
    add_test(NAME cli_tools_${tool}
             COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/cli_tools.py --costar $<TARGET_FILE:costar-cli>
                     --data ${boots_dir} --out ${CMAKE_CURRENT_BINARY_DIR}/cli_tools ${with_gdb} ${tool})
    set_tests_properties(cli_tools_${tool} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300 LABELS arm)
  endforeach()
endif()

if(Python3_FOUND)
  set(out ${CMAKE_CURRENT_BINARY_DIR})
  costar_add_target_script(translate translate.py --costar $<TARGET_FILE:costar-cli> --out ${out}/translate)
  set_tests_properties(translate PROPERTIES LABELS translate)
  foreach(tool gdb gdb_errors coverage execution_trace pcap record state hooks profile)
    set(with_gdb "")
    if(COSTAR_RISCV_GDB)
      set(with_gdb --gdb ${COSTAR_RISCV_GDB})
    endif()
    add_test(NAME cli_tools_${tool}
             COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/cli_tools.py --costar $<TARGET_FILE:costar_boards>
                     --data ${CMAKE_CURRENT_SOURCE_DIR}/tooling --out ${out}/cli_tools ${with_gdb} ${tool})
    set_tests_properties(cli_tools_${tool} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300 LABELS riscv)
  endforeach()
  if(COSTAR_COVERAGE)
    # Saving and restoring several snapshots with atomic gcov counters can take
    # over five minutes in total. cli_tools.py still limits each command to 60 s.
    set_tests_properties(cli_tools_state PROPERTIES TIMEOUT 900)
  endif()
  if(COSTAR_QEMU_RISCV32)
    costar_add_target_script(riscv_random riscv_random.py --qemu ${COSTAR_QEMU_RISCV32} --out ${out}/random --rounds 4)
    costar_add_target_script(riscv_time riscv_random.py --qemu ${COSTAR_QEMU_RISCV32} --out ${out}/time --time --rounds 4)
  endif()
  if(COSTAR_RISCV_TESTS AND COSTAR_RISCV_GCC)
    costar_add_target_script(riscv_tests riscv_tests.py --suite ${COSTAR_RISCV_TESTS} --cc ${COSTAR_RISCV_GCC}
                             --out ${out}/riscv-tests)
  endif()
  if(COSTAR_RISCV_ARCH_TEST AND COSTAR_SAIL_RISCV AND COSTAR_RISCV_GCC)
    foreach(shard RANGE 7)  # each takes minutes, mostly in the reference
      costar_add_target_script(riscv_arch_test_${shard} riscv_arch_test.py --suite ${COSTAR_RISCV_ARCH_TEST}
                               --reference ${COSTAR_SAIL_RISCV} --cc ${COSTAR_RISCV_GCC} --out ${out}/arch-${shard}
                               --shard ${shard}/8 --jobs 2)
    endforeach()
  endif()
endif()

if(Python3_FOUND)
  # The RP2040's ROM in the tree is made from the sources beside it.
  add_test(NAME rp2040_rom_is_current
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/src/costar/target/rp2040/rom/build.py --check)
endif()

# Zephyr's kernel suites, built for boards that QEMU has too and compared with
# it (arm/zephyr/suites.py).  Off by default: each is a Zephyr build of a
# minute or more.  Finds arm-none-eabi-gcc by $CROSS and QEMU by $QEMU, and is
# skipped without the former.
add_executable(costar_arm_zephyr_run arm/zephyr/run.cpp)
target_link_libraries(costar_arm_zephyr_run PRIVATE costar)
costar_instrument(costar_arm_zephyr_run)
option(COSTAR_ARM_ZEPHYR_TESTS "Test the Cortex-M cores with Zephyr's kernel suites" OFF)
if(COSTAR_ARM_ZEPHYR_TESTS)
  foreach(board qemu_cortex_m0 qemu_cortex_m3 mps2/an386 mps2/an521/cpu0)
    string(REPLACE "/" "_" name arm_zephyr_${board})
    add_test(NAME ${name}
      COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/arm/zephyr/suites.py --runner $<TARGET_FILE:costar_arm_zephyr_run>
              --build ${CMAKE_CURRENT_BINARY_DIR}/arm_zephyr --board ${board})
    set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77 LABELS zephyr-arm TIMEOUT 3600)
    if(COSTAR_ZEPHYR_BASE)
      set_tests_properties(${name} PROPERTIES ENVIRONMENT "ZEPHYR_BASE=${COSTAR_ZEPHYR_BASE}")
    endif()
  endforeach()
endif()

# The tool that compares boards with devicetrees, on some of the test's own.
if(Python3_FOUND AND Python3_VERSION VERSION_GREATER_EQUAL 3.11)  # for tomllib
  add_test(NAME from_devicetree COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/from_devicetree_test.py)
endif()

# The boards against their sources, where those are installed: Zephyr's
# devicetrees, and the vendors' SVD files (-DCOSTAR_SVD_DIR=<directory with
# STM32F407.svd, nrf52840.svd ...>).  Without the STM32 HAL module the first can compare
# only Nordic's, and counts as skipped.
if(COSTAR_ZEPHYR_BASE AND COSTAR_ZEPHYR_PYTHON)
  add_test(NAME boards_agree_with_devicetree COMMAND ${COSTAR_ZEPHYR_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/boards_devicetree_test.py ${COSTAR_ZEPHYR_BASE} ${COSTAR_HAL_STM32}
    --load $<TARGET_FILE:costar_dump_registers>)
  set_tests_properties(boards_agree_with_devicetree PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300)
endif()
add_executable(costar_dump_registers dump_registers.cpp)
target_link_libraries(costar_dump_registers PRIVATE costar)
costar_instrument(costar_dump_registers)
# Runs an ELF file on a board file, with wires, inputs and a second board.
add_executable(costar_run_board run_board.cpp)
target_link_libraries(costar_run_board PRIVATE costar)
costar_instrument(costar_run_board)
if(Python3_FOUND)
  add_test(NAME run_board COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/run_board_test.py
    $<TARGET_FILE:costar_run_board> ${CMAKE_CURRENT_BINARY_DIR}/run_board)
endif()
set(COSTAR_SVD_DIR "" CACHE PATH "Directory of the chips' SVD files, to check the models against")
if(COSTAR_SVD_DIR AND Python3_FOUND)
  foreach(board IN ITEMS stm32f4_disco:STM32F407 nucleo_f401re:STM32F401 nucleo_f411re:STM32F411
                         nucleo_f429zi:STM32F429 nucleo_f446re:STM32F446 nucleo_f072rb:STM32F072x
                         nucleo_f091rc:STM32F091x nucleo_f103rb:STM32F103xx nucleo_f303re:STM32F303 nucleo_g071rb:STM32G071
                         nucleo_g0b1re:STM32G0B1 nucleo_g474re:STM32G474xx nucleo_l073rz:STM32L0x3 nucleo_l432kc:STM32L4x2
                         nucleo_l476rg:STM32L4x6 nucleo_f746zg:STM32F7x6 nucleo_f767zi:STM32F7x7
                         nucleo_h743zi:STM32H743x nucleo_h753zi:STM32H753x nrf52840dk:nrf52840 rpi_pico:RP2040)
    string(REPLACE ":" ";" board ${board})
    list(GET board 0 name)
    list(GET board 1 chip)
    add_test(NAME registers_agree_with_svd_${name} COMMAND sh -c
      "$<TARGET_FILE:costar_dump_registers> ${PROJECT_SOURCE_DIR}/boards/${name}.toml > ${name}.registers && ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/boards/svd.py ${COSTAR_SVD_DIR}/${chip}.svd --check ${name}.registers")
  endforeach()
endif()

# Other people's firmware on the boards (drivers/run_suites.py).  Off by default:
# they are some 200 Zephyr builds and hundreds of ST's examples.
option(COSTAR_STM32_DRIVER_TESTS "Test the STM32 boards with Zephyr's driver tests and ST's examples" OFF)
foreach(family IN ITEMS F4 L4 G0 F1 F7 H7)
  set(COSTAR_CUBE_${family} "" CACHE PATH "A clone of STM32Cube${family} with its submodules, for its examples")
endforeach()
set(COSTAR_PICO_EXAMPLES "" CACHE PATH "A clone of Raspberry Pi's pico-examples, to run them")
set(COSTAR_PICO_SDK "" CACHE PATH "A clone of pico-sdk, for COSTAR_PICO_EXAMPLES")
if(COSTAR_STM32_DRIVER_TESTS)
  set(run_suites ${CMAKE_CURRENT_SOURCE_DIR}/drivers/run_suites.py)
  set(suites_dir ${CMAKE_CURRENT_BINARY_DIR}/driver_suites)
  if(COSTAR_ZEPHYR_BASE AND COSTAR_ZEPHYR_PYTHON)
    add_test(NAME stm32_zephyr_drivers COMMAND ${COSTAR_ZEPHYR_PYTHON} ${run_suites} zephyr
      ${COSTAR_ZEPHYR_BASE} $<TARGET_FILE:costar_run_board> ${suites_dir}/zephyr)
  endif()
  foreach(family IN ITEMS F4 L4 G0 F1 F7 H7)
    if(COSTAR_CUBE_${family} AND Python3_FOUND)
      add_test(NAME stm32_cube_examples_${family} COMMAND ${Python3_EXECUTABLE} ${run_suites} cube
        ${COSTAR_CUBE_${family}} $<TARGET_FILE:costar_run_board> ${suites_dir}/cube)
    endif()
  endforeach()
  if(COSTAR_PICO_EXAMPLES AND COSTAR_PICO_SDK AND Python3_FOUND)
    add_test(NAME pico_examples COMMAND ${CMAKE_COMMAND} -E env PICO_SDK_PATH=${COSTAR_PICO_SDK}
      ${Python3_EXECUTABLE} ${run_suites} pico ${COSTAR_PICO_EXAMPLES} $<TARGET_FILE:costar_run_board>
      ${suites_dir}/pico)
  endif()
  foreach(test IN ITEMS stm32_zephyr_drivers stm32_cube_examples_F4 stm32_cube_examples_L4 stm32_cube_examples_G0 stm32_cube_examples_F1
                         stm32_cube_examples_F7 stm32_cube_examples_H7 pico_examples)
    if(TEST ${test})
      set_tests_properties(${test} PROPERTIES SKIP_RETURN_CODE 77 LABELS stm32-drivers TIMEOUT 7200)
    endif()
  endforeach()
endif()
