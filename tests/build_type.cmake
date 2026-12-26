# Which optimization images get: -O2 unless the project chose a build type or
# an -O option itself.  Configures a project with one image; builds nothing.
#   cmake -DSOURCE=<costar> -DKERNEL=<FreeRTOS-Kernel> -DDIR=<scratch dir> -DGENERATOR=<...> [-DMAKE_PROGRAM=<...>]
#         -DCOMPILER=<cc> -P build_type.cmake
file(REMOVE_RECURSE ${DIR})
file(WRITE ${DIR}/CMakeLists.txt "cmake_minimum_required(VERSION 3.28)
project(parent C CXX)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(\${PARENT_OPTIONS})
include(${SOURCE}/cmake/CostarFirmware.cmake)
costar_add_freertos_image(image SOURCES ${SOURCE}/firmware/freertos_ping_pong/main.c
                          CONFIG_DIR ${SOURCE}/firmware/freertos_config)
")
function(check expected)
  file(REMOVE_RECURSE ${DIR}/build)
  execute_process(COMMAND ${CMAKE_COMMAND} -S ${DIR} -B ${DIR}/build -G ${GENERATOR} -DCMAKE_MAKE_PROGRAM=${MAKE_PROGRAM}
                          -DCMAKE_C_COMPILER=${COMPILER} -DCOSTAR_FREERTOS_KERNEL_DIR=${KERNEL} ${ARGN}
                  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE out)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "${ARGN}: configuring failed:\n${out}")
  endif()
  file(READ ${DIR}/build/compile_commands.json commands)
  string(JSON command GET "${commands}" 0 command)
  string(REGEX MATCHALL " -O[^ ]*| -DNDEBUG" flags "${command}")
  if(NOT flags STREQUAL expected)
    message(FATAL_ERROR "'${ARGN}': expected '${expected}', got '${flags}' in:\n${command}")
  endif()
endfunction()
check(" -O2")
check("" -DCMAKE_BUILD_TYPE=Debug)
check(" -O3; -DNDEBUG" -DCMAKE_BUILD_TYPE=Release)
check(" -O1" -DCMAKE_C_FLAGS=-O1)
check(" -O0" -DPARENT_OPTIONS=-O0)
check("" -DCOSTAR_SANITIZE=address)
file(REMOVE_RECURSE ${DIR})
