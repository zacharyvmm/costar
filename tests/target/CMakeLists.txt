# Target binaries on costar: cores, buses, peripherals and boards; and beside
# an image built for the host.
add_executable(costar_target_tests ../main.cpp
  bus_test.cpp
  coverage_test.cpp
  elf_test.cpp
  gdb_test.cpp
  lookahead_test.cpp
  riscv_arithmetic_test.cpp
  riscv_core_test.cpp
  riscv_interrupts_test.cpp
  riscv_peripherals_test.cpp
  riscv_replay_test.cpp
  session_test.cpp
  system_test.cpp
  world_test.cpp)
target_link_libraries(costar_target_tests PRIVATE costar doctest::doctest)
target_compile_definitions(costar_target_tests PRIVATE ECHO_IMAGE="$<TARGET_FILE:freertos_echo>"
                                                       COSTAR_TARGET_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}")
add_dependencies(costar_target_tests freertos_echo)
set_source_files_properties(riscv_arithmetic_test.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-frounding-math")
costar_instrument(costar_target_tests)
costar_optimize_by_default(costar_target_tests)  # its copies of inline functions may be the engine's too
add_test(NAME costar_target_tests COMMAND costar_target_tests)
set_tests_properties(costar_target_tests PROPERTIES TIMEOUT 300)

# Runs one ELF file on one of costar's boards.
add_executable(costar_run_elf run_elf.cpp)
target_link_libraries(costar_run_elf PRIVATE costar)
costar_instrument(costar_run_elf)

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

if(Python3_FOUND)
  set(out ${CMAKE_CURRENT_BINARY_DIR})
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
