# The compiler plugin behind YIELD_ON_VOLATILE (ports/common/yield_plugin):
# a GCC plugin or an LLVM pass, built for the C compiler in use, when CMake
# configures, the first time an image asks for it.
#
#   costar_yield_plugin(<out>)
#
# sets <out> to the plugin's file, or to nothing if it can't be built, and
# then says why, once.  A plugin works only in the compiler version whose
# headers it was built with, and compilers' packages leave those headers out.
#
# COSTAR_YIELD_PLUGIN_DIR is where it's built: builds inside this one (Zephyr
# images) share it.

set(COSTAR_YIELD_PLUGIN_INCLUDES "" CACHE STRING
    "More include directories for building the YIELD_ON_VOLATILE compiler plugin (its compiler's plugin headers)")
set(COSTAR_YIELD_PLUGIN_DIR ${CMAKE_BINARY_DIR}/costar-yield-plugin CACHE PATH "Where the YIELD_ON_VOLATILE plugin is built")
set(_costar_yield_sources ${CMAKE_CURRENT_LIST_DIR}/../ports/common/yield_plugin)

function(costar_yield_plugin out)
  get_property(tried GLOBAL PROPERTY costar_yield_plugin_tried)
  if(NOT tried)
    set_property(GLOBAL PROPERTY costar_yield_plugin_tried ON)
    _costar_build_yield_plugin(plugin problem)
    set_property(GLOBAL PROPERTY costar_yield_plugin "${plugin}")
    set_property(GLOBAL PROPERTY costar_yield_plugin_problem "${problem}")
    if(problem)
      message(STATUS "YIELD_ON_VOLATILE is not available: ${problem}")
    endif()
  endif()
  get_property(plugin GLOBAL PROPERTY costar_yield_plugin)
  set(${out} "${plugin}" PARENT_SCOPE)
endfunction()

# For image `name`, which needs the plugin.
function(_costar_require_yield_plugin name out)
  costar_yield_plugin(plugin)
  if(NOT plugin)
    get_property(problem GLOBAL PROPERTY costar_yield_plugin_problem)
    message(FATAL_ERROR "${name} has YIELD_ON_VOLATILE, which is not available: ${problem}")
  endif()
  set(${out} ${plugin} PARENT_SCOPE)
endfunction()

# The compile option that loads the plugin.
function(_costar_yield_plugin_option plugin out)
  if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    set(${out} -fplugin=${plugin} PARENT_SCOPE)
  else()
    set(${out} -fpass-plugin=${plugin} PARENT_SCOPE)
  endif()
endfunction()

function(_costar_build_yield_plugin plugin_out problem_out)
  set(${plugin_out} "" PARENT_SCOPE)
  set(instead "Or use INSTRUMENT: it needs no plugin, and busy loops end too, but every basic block then costs time.")
  string(REGEX MATCH "^[0-9]+" major "${CMAKE_C_COMPILER_VERSION}")

  # Which plugin, and where the compiler's headers are.
  if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    set(source ${_costar_yield_sources}/gcc.cc)
    set(header gcc-plugin.h)
    set(package "gcc-${major}-plugin-dev (Debian, Ubuntu) or gcc-plugin-devel (Fedora)")
    execute_process(COMMAND ${CMAKE_C_COMPILER} -print-file-name=plugin
                    OUTPUT_VARIABLE plugin_dir OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    set(includes ${COSTAR_YIELD_PLUGIN_INCLUDES} ${plugin_dir}/include)
  elseif(CMAKE_C_COMPILER_ID STREQUAL "Clang")
    set(source ${_costar_yield_sources}/llvm.cpp)
    set(header llvm/Passes/PassBuilder.h)
    set(package "llvm-${major}-dev (Debian, Ubuntu), llvm-devel (Fedora) or Homebrew's llvm")
    execute_process(COMMAND ${CMAKE_C_COMPILER} -print-resource-dir  # <prefix>/lib/clang/<version>
                    OUTPUT_VARIABLE resources OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    set(includes ${COSTAR_YIELD_PLUGIN_INCLUDES} ${resources}/../../../include)
  else()
    set(${problem_out} "${CMAKE_C_COMPILER_ID} loads no compiler plugins that costar has: use GCC, or Clang from LLVM. ${instead}"
        PARENT_SCOPE)
    return()
  endif()
  find_file(found ${header} PATHS ${includes} NO_CACHE NO_DEFAULT_PATH)
  if(NOT found)
    set(${problem_out}
        "there are no plugin headers for ${CMAKE_C_COMPILER_ID} ${CMAKE_C_COMPILER_VERSION}: no ${header} in ${includes}. \
Install ${package}, or set COSTAR_YIELD_PLUGIN_INCLUDES. ${instead}" PARENT_SCOPE)
    return()
  endif()
  if(NOT CMAKE_CXX_COMPILER)
    set(${problem_out} "building its compiler plugin needs C++ (project(... LANGUAGES C CXX)). ${instead}" PARENT_SCOPE)
    return()
  endif()

  # Build it, unless it's there: named for what went into it.  The project's
  # own flags don't apply: the plugin is part of the compiler, not of firmware.
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${source})
  file(SHA256 ${source} source_hash)
  string(SHA256 key "${source_hash} ${CMAKE_C_COMPILER} ${CMAKE_C_COMPILER_VERSION} ${CMAKE_CXX_COMPILER} ${includes}")
  string(SUBSTRING ${key} 0 12 key)
  set(plugin ${COSTAR_YIELD_PLUGIN_DIR}/costar-yield-${key}${CMAKE_SHARED_MODULE_SUFFIX})
  if(NOT EXISTS ${plugin})
    message(STATUS "Building the YIELD_ON_VOLATILE plugin for ${CMAKE_C_COMPILER_ID} ${CMAKE_C_COMPILER_VERSION}")
    list(TRANSFORM includes PREPEND -I)
    set(link -shared -fPIC)
    if(APPLE)
      set(link -bundle -undefined dynamic_lookup)  # its symbols are the compiler's
    endif()
    file(MAKE_DIRECTORY ${COSTAR_YIELD_PLUGIN_DIR})
    execute_process(COMMAND ${CMAKE_CXX_COMPILER} -std=c++17 -O2 -fno-rtti -w ${includes} ${link} ${source} -o ${plugin}.new
                    RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(result EQUAL 0)
      _costar_try_yield_plugin(${plugin}.new result output)
    endif()
    if(NOT result EQUAL 0)
      file(WRITE ${plugin}.log "${output}")
      set(${problem_out} "its compiler plugin doesn't work with ${CMAKE_C_COMPILER} (see ${plugin}.log). ${instead}" PARENT_SCOPE)
      return()
    endif()
    file(RENAME ${plugin}.new ${plugin})
  endif()
  set(${plugin_out} ${plugin} PARENT_SCOPE)
  set(${problem_out} "" PARENT_SCOPE)
endfunction()

# Compile a busy loop with the plugin: the compiler must load it, and the
# object must call busy_poll.c.
function(_costar_try_yield_plugin plugin result_out output_out)
  set(probe ${plugin}.probe)
  file(WRITE ${probe}.c "volatile int flag;\nvoid wait(void) { while (!flag) {} }\n")
  _costar_yield_plugin_option(${plugin} option)
  execute_process(COMMAND ${CMAKE_C_COMPILER} ${option} -c ${probe}.c -o ${probe}.o
                  RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
  if(result EQUAL 0)
    file(STRINGS ${probe}.o calls REGEX costar_loads_spent)
    if(NOT calls)
      set(result 1)
      set(output "${option} left a busy loop as it was")
    endif()
  endif()
  file(REMOVE ${probe}.c ${probe}.o)
  set(${result_out} ${result} PARENT_SCOPE)
  set(${output_out} "${output}" PARENT_SCOPE)
endfunction()
