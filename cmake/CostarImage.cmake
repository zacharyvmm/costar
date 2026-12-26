# How an image is compiled and linked: what the costar_add_*_image()
# functions (CostarFirmware.cmake) share.

include(${CMAKE_CURRENT_LIST_DIR}/CostarYieldPlugin.cmake)

set(COSTAR_TIME_OPTIONS INSTRUMENT INSTRUMENT_KERNEL YIELD_ON_VOLATILE)

# The one of COSTAR_TIME_OPTIONS that the caller's cmake_parse_arguments(ARG
# ...) found, or nothing.
function(_costar_time_option name out)
  set(chosen)
  foreach(option IN LISTS COSTAR_TIME_OPTIONS)
    if(ARG_${option})
      list(APPEND chosen ${option})
    endif()
  endforeach()
  list(LENGTH chosen count)
  if(count GREATER 1)
    list(JOIN chosen " and " chosen)
    message(FATAL_ERROR "${name}: ${chosen} exclude each other (INSTRUMENT already lets time pass in busy loops)")
  endif()
  set(${out} ${chosen} PARENT_SCOPE)
endfunction()

# Compile `sources` with `options` for image `name` only: other images may
# share them, and compile them as they are.
function(_costar_source_options name options)
  set_property(SOURCE ${ARGN} APPEND PROPERTY COMPILE_OPTIONS "$<$<STREQUAL:$<TARGET_PROPERTY:NAME>,${name}>:${options}>")
endfunction()

# The image `name`: the application (APP), its RTOS (KERNEL and PORT), and
# costar's stub.  TIME is one of COSTAR_TIME_OPTIONS, or nothing.
function(_costar_add_image name)
  cmake_parse_arguments(IMAGE "" "TIME" "APP;KERNEL;PORT;INCLUDES;DEFINITIONS" ${ARGN})
  set(time_sources)
  if(IMAGE_TIME)
    set(time_sources ${COSTAR_ROOT}/ports/common/busy_poll.c)
  endif()
  if(IMAGE_TIME STREQUAL "YIELD_ON_VOLATILE")
    _costar_require_yield_plugin(${name} plugin)
    _costar_yield_plugin_option(${plugin} option)
    _costar_source_options(${name} ${option} ${IMAGE_APP})
  elseif(IMAGE_TIME)
    set(instrumented ${IMAGE_APP})
    if(IMAGE_TIME STREQUAL "INSTRUMENT_KERNEL")
      list(APPEND instrumented ${IMAGE_KERNEL})
    endif()
    _costar_source_options(${name} -fsanitize-coverage=trace-pc ${instrumented})
    if(WIN32 AND CMAKE_C_COMPILER_ID STREQUAL "Clang")
      # Or their objects ask the linker for a sanitizer's runtime.
      _costar_source_options(${name} -fno-rtlib-defaultlib ${instrumented})
    endif()
  endif()

  add_library(${name} MODULE ${IMAGE_APP} ${time_sources} ${IMAGE_KERNEL} ${IMAGE_PORT}
                             ${COSTAR_ROOT}/ports/common/image_stub.c)
  target_include_directories(${name} PRIVATE ${IMAGE_INCLUDES} ${COSTAR_ROOT}/include)
  target_compile_definitions(${name} PRIVATE ${IMAGE_DEFINITIONS})
  _costar_link_as_image(${name})
  costar_optimize_by_default(${name})
  costar_same_arithmetic_everywhere(${name})
  costar_instrument(${name})
endfunction()

# Images are linked with --no-undefined, except where a sanitizer's runtime
# comes from the program (Clang links it into executables only).
set(costar_image_no_undefined -Wl,--no-undefined)
if(COSTAR_SANITIZE AND CMAKE_C_COMPILER_ID MATCHES "Clang")
  set(costar_image_no_undefined)
endif()

# Target `name` (a MODULE library) is <name>.so, on every host, so scenarios
# name images the same everywhere.  It exports only the entry points in
# costar_host.h, in the linker's own language for that: everything else binds
# inside the image.
function(_costar_link_as_image name)
  if(APPLE)
    set(exports ${COSTAR_ROOT}/ports/common/image.exports)
    target_link_options(${name} PRIVATE -Wl,-exported_symbols_list,${exports})
  elseif(WIN32)
    set(exports ${COSTAR_ROOT}/ports/common/image.def)
    target_sources(${name} PRIVATE ${exports})
  else()
    set(exports ${COSTAR_ROOT}/ports/common/image.map)
    target_link_options(${name} PRIVATE -Wl,--version-script=${exports} ${costar_image_no_undefined})
  endif()
  set_target_properties(${name} PROPERTIES PREFIX "" SUFFIX ".so" POSITION_INDEPENDENT_CODE ON)
  set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS ${exports})
endfunction()
