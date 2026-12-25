# Target binaries on costar: cores, buses, peripherals and boards.  Needs no
# firmware image built for the host.
add_executable(costar_target_tests ../main.cpp
  bus_test.cpp
  elf_test.cpp
  riscv_arithmetic_test.cpp
  riscv_core_test.cpp
  riscv_interrupts_test.cpp
  riscv_peripherals_test.cpp
  riscv_replay_test.cpp
  system_test.cpp)
target_link_libraries(costar_target_tests PRIVATE costar doctest::doctest)
target_compile_definitions(costar_target_tests PRIVATE COSTAR_TARGET_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}")
set_source_files_properties(riscv_arithmetic_test.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-frounding-math")
costar_instrument(costar_target_tests)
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
find_program(COSTAR_QEMU_RISCV32 qemu-system-riscv32 DOC "QEMU to compare the RISC-V core with")
find_program(COSTAR_SAIL_RISCV sail_riscv_sim DOC "Sail RISC-V model, the reference of riscv-arch-test")
set(COSTAR_RISCV_TESTS "" CACHE PATH "Checkout of riscv-software-src/riscv-tests, with its env submodule")
set(COSTAR_RISCV_ARCH_TEST "" CACHE PATH "Checkout of riscv-non-isa/riscv-arch-test, release 3")

# NAME SCRIPT ARGUMENTS...: one of the scripts here.  Exit status 77 is a skip.
function(costar_add_target_script name script)
  add_test(NAME ${name} COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/${script} --run $<TARGET_FILE:costar_run_elf> ${ARGN})
  set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 900 LABELS riscv)
endfunction()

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
