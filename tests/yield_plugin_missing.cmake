# An image with YIELD_ON_VOLATILE, configured with a compiler that costar has
# no plugin for, must stop CMake with the reason and with what to use instead.
#   cmake -DSOURCE=<costar> -DDIR=<scratch> -DGENERATOR=<...> [-DMAKE_PROGRAM=<...>]
#         -DCOMPILER=<C compiler> -P yield_plugin_missing.cmake
file(REMOVE_RECURSE ${DIR})
file(WRITE ${DIR}/project/CMakeLists.txt "
cmake_minimum_required(VERSION 3.20)
project(yield_plugin_missing C)
set(CMAKE_C_COMPILER_ID SomeOther)
include(${SOURCE}/cmake/CostarFirmware.cmake)
costar_add_bare_image(flags SOURCES ${SOURCE}/firmware/bare_flags/main.c YIELD_ON_VOLATILE)
")
execute_process(
  COMMAND ${CMAKE_COMMAND} -S ${DIR}/project -B ${DIR}/build -G ${GENERATOR} -DCMAKE_MAKE_PROGRAM=${MAKE_PROGRAM}
          -DCMAKE_C_COMPILER=${COMPILER}
  RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
string(REGEX REPLACE "[ \n]+" " " output "${output}")  # CMake wraps its messages
foreach(expected "flags has YIELD_ON_VOLATILE, which is not available: SomeOther" "Or use INSTRUMENT")
  string(FIND "${output}" "${expected}" at)
  if(result EQUAL 0 OR at EQUAL -1)
    message(FATAL_ERROR "expected an error with '${expected}', got (${result}):\n${output}")
  endif()
endforeach()
file(REMOVE_RECURSE ${DIR})
