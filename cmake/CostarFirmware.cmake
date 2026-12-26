# Build firmware images that costar can load.
#
#   costar_add_freertos_image(<name>
#       SOURCES <app sources...>
#       CONFIG_DIR <directory containing FreeRTOSConfig.h>
#       [DEFINITIONS <compile definitions...>]
#       [HEAP heap_4]                 # heap_costar in AddressSanitizer builds
#       [INSTRUMENT | INSTRUMENT_KERNEL | YIELD_ON_VOLATILE])
#
#   costar_add_threadx_image(<name>
#       SOURCES <app sources...>
#       [CONFIG_DIR <directory containing tx_user.h>]
#       [DEFINITIONS <compile definitions...>]
#       [INSTRUMENT | INSTRUMENT_KERNEL | YIELD_ON_VOLATILE])
#
#   costar_add_bare_image(<name>      # no RTOS: see ports/bare/costar_bare.h
#       SOURCES <app sources...>
#       [DEFINITIONS <compile definitions...>]
#       [INSTRUMENT | YIELD_ON_VOLATILE])
#
#   costar_add_zephyr_image()         # below
#
# An image is a shared object containing the unmodified RTOS kernel, the
# costar port, and the application.  It exports only costar_image_reset() and
# costar_image_attach(), so costar can load several independent copies.
#
# HEAP is one of FreeRTOS's heaps, or heap_costar
# (ports/freertos/heap_costar.c): a host malloc() per block, so that
# AddressSanitizer sees firmware's heap bugs.
#
# By default code takes no time, and a busy loop (`while (!flag) {}`) stops
# the world.  Three options change that for an image:
# - INSTRUMENT makes application code take time and be preemptible: the
#   application's sources are compiled with -fsanitize-coverage=trace-pc, and
#   ports/common/busy_poll.c charges virtual time for their basic blocks, at
#   the machine's speed, and lets interrupts in (see that file).
# - INSTRUMENT_KERNEL does the same for the kernel and the heap too, so that
#   the kernel's work, in tasks and in ISRs (the tick), costs time.  The port
#   is never instrumented.
# - YIELD_ON_VOLATILE only makes the application's volatile and atomic loads
#   take time, so busy loops on them end, at no measurable cost to other code.
#   It needs a compiler plugin (cmake/CostarYieldPlugin.cmake).

set(COSTAR_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

# Sanitizer and coverage builds.  Every image built with the functions below
# gets them, and so does any target given to costar_instrument(): build the
# program that loads the images the same way (costar's own targets are).
set(COSTAR_SANITIZE "" CACHE STRING "Sanitizers for costar and its images, e.g. address,undefined")
option(COSTAR_COVERAGE "Build costar and its images with gcov coverage" OFF)

function(costar_instrument target)
  set(scope PRIVATE)
  get_target_property(type ${target} TYPE)
  if(type STREQUAL STATIC_LIBRARY)
    set(scope PUBLIC)  # what links it needs the runtime
  endif()
  if(COSTAR_SANITIZE)
    # Every finding is fatal, so a test fails on it.
    target_compile_options(${target} PRIVATE -fsanitize=${COSTAR_SANITIZE} -fno-sanitize-recover=all
                                             -fno-omit-frame-pointer)
    target_link_options(${target} ${scope} -fsanitize=${COSTAR_SANITIZE})
  endif()
  if(COSTAR_COVERAGE)
    # Atomic counters: sessions, bridges and tests run costar code on several
    # host threads, and racing increments corrupt the counts (gcov then shows
    # negative ones).
    target_compile_options(${target} PRIVATE --coverage -fprofile-update=atomic)
    target_link_options(${target} ${scope} --coverage)
  endif()
endfunction()

# Optimize a target of costar's (-O2, or another level given after it) when
# the project hasn't said how to
# build: no CMAKE_BUILD_TYPE, and no -O option of its own.  Without one a
# compiler doesn't optimize at all, and simulations take several times as
# long.  Sanitizer and coverage builds stay as they are, for exact reports.
function(costar_optimize_by_default target)
  set(level -O2)
  if(ARGC GREATER 1)
    set(level ${ARGV1})
  endif()
  get_directory_property(directory_options COMPILE_OPTIONS)
  if(COSTAR_SANITIZE OR COSTAR_COVERAGE
     OR " ${CMAKE_C_FLAGS} ${CMAKE_CXX_FLAGS} ${directory_options}" MATCHES "[ ;]-O")
    return()
  endif()
  target_compile_options(${target} PRIVATE $<$<STREQUAL:$<CONFIG>,>:${level}>)
endfunction()

# Compilers may fuse a multiplication and the addition behind it, which rounds
# once instead of twice, and do so on arm64 but not on x86_64.  Results, and so
# traces, must not depend on the host.  (costar's targets and images only.)
function(costar_same_arithmetic_everywhere target)
  target_compile_options(${target} PRIVATE -ffp-contract=off)
endfunction()

include(${CMAKE_CURRENT_LIST_DIR}/CostarImage.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/CostarThreadX.cmake)

set(COSTAR_FREERTOS_KERNEL_DIR ${COSTAR_ROOT}/third_party/FreeRTOS-Kernel
    CACHE PATH "FreeRTOS-Kernel source tree")

function(costar_add_freertos_image name)
  cmake_parse_arguments(ARG "${COSTAR_TIME_OPTIONS}" "CONFIG_DIR;HEAP" "SOURCES;DEFINITIONS" ${ARGN})
  _costar_time_option(${name} time)
  if(NOT ARG_HEAP AND COSTAR_SANITIZE MATCHES "address")
    set(ARG_HEAP heap_costar)  # ASan can't see inside heap_4's static array
  elseif(NOT ARG_HEAP)
    set(ARG_HEAP heap_4)
  endif()
  if(ARG_HEAP STREQUAL "heap_costar")
    set(heap ${COSTAR_ROOT}/ports/freertos/heap_costar.c)
  else()
    set(heap ${COSTAR_FREERTOS_KERNEL_DIR}/portable/MemMang/${ARG_HEAP}.c)
  endif()
  set(kernel ${COSTAR_FREERTOS_KERNEL_DIR})
  _costar_add_image(${name}
    APP ${ARG_SOURCES}
    KERNEL ${kernel}/tasks.c ${kernel}/queue.c ${kernel}/list.c ${kernel}/timers.c
           ${kernel}/event_groups.c ${kernel}/stream_buffer.c ${heap}
    PORT ${COSTAR_ROOT}/ports/freertos/port.c
    INCLUDES ${ARG_CONFIG_DIR} ${kernel}/include ${COSTAR_ROOT}/ports/freertos
    DEFINITIONS ${ARG_DEFINITIONS}
    TIME ${time})
endfunction()

function(costar_add_threadx_image name)
  cmake_parse_arguments(ARG "${COSTAR_TIME_OPTIONS}" "CONFIG_DIR" "SOURCES;DEFINITIONS" ${ARGN})
  _costar_time_option(${name} time)
  _costar_threadx_source(threadx)
  file(GLOB kernel_sources ${threadx}/common/src/*.c)
  if(ARG_CONFIG_DIR)
    list(APPEND ARG_DEFINITIONS TX_INCLUDE_USER_DEFINE_FILE)
  endif()
  _costar_add_image(${name}
    APP ${ARG_SOURCES}
    KERNEL ${kernel_sources}
    PORT ${COSTAR_ROOT}/ports/threadx/tx_costar.c
    INCLUDES ${ARG_CONFIG_DIR} ${COSTAR_ROOT}/ports/threadx ${threadx}/common/inc
    DEFINITIONS ${ARG_DEFINITIONS}
    TIME ${time})
endfunction()

function(costar_add_bare_image name)
  cmake_parse_arguments(ARG "${COSTAR_TIME_OPTIONS}" "" "SOURCES;DEFINITIONS" ${ARGN})
  _costar_time_option(${name} time)
  _costar_add_image(${name}
    APP ${ARG_SOURCES}
    PORT ${COSTAR_ROOT}/ports/bare/bare.c
    INCLUDES ${COSTAR_ROOT}/ports/bare
    DEFINITIONS ${ARG_DEFINITIONS}
    TIME ${time})
endfunction()

#   costar_add_zephyr_image(<name>
#       APP_DIR <Zephyr application directory>
#       [BOARD <board>]               # default: native_sim/native/64, or native_sim
#       [ZEPHYR_ARGS <extra -D... for the Zephyr build>]
#       [INSTRUMENT | INSTRUMENT_KERNEL | YIELD_ON_VOLATILE])
#
# Builds the application with an ordinary Zephyr native_sim build, then links
# its embedded part (zephyr/zephyr.elf) with costar's native_sim runner
# instead of Zephyr's.  The build includes costar's Zephyr module
# (ports/zephyr/module), whose drivers put costar devices behind Zephyr's
# UART and flash APIs.  Needs COSTAR_ZEPHYR_BASE (default: $ENV{ZEPHYR_BASE}),
# a Python with Zephyr's requirements (COSTAR_ZEPHYR_PYTHON, default:
# $ENV{COSTAR_ZEPHYR_PYTHON}, else python3 on the PATH) and GNU Make
# (COSTAR_ZEPHYR_MAKE), which Zephyr's native_sim build needs anyway.
#
# INSTRUMENT, INSTRUMENT_KERNEL and YIELD_ON_VOLATILE are as for FreeRTOS
# images: costar's Zephyr module adds their flags to the application's sources
# (the Zephyr build's `app` library), and with INSTRUMENT_KERNEL also to
# Zephyr's `kernel` library.  YIELD_ON_VOLATILE's plugin is built for the
# compiler that Zephyr uses.
#
# The image is loaded into the program that runs it, so it must have the
# program's word size: the default board is the 64-bit native_sim/native/64
# in a 64-bit build, and the 32-bit native_sim in a 32-bit one
# (cmake/toolchains/linux-i686.cmake).

set(COSTAR_ZEPHYR_BASE "$ENV{ZEPHYR_BASE}" CACHE PATH "Zephyr source tree; enables Zephyr images")
if(DEFINED ENV{COSTAR_ZEPHYR_PYTHON})
  set(COSTAR_ZEPHYR_PYTHON "$ENV{COSTAR_ZEPHYR_PYTHON}" CACHE FILEPATH "Python with Zephyr's requirements installed")
endif()
find_program(COSTAR_ZEPHYR_PYTHON NAMES python3 python DOC "Python with Zephyr's requirements installed")
find_program(COSTAR_ZEPHYR_MAKE make DOC "GNU Make, which expands the native_sim runner's link inputs")
find_program(COSTAR_ZEPHYR_NINJA ninja DOC "Ninja for Zephyr builds (falls back to Make)")
find_program(COSTAR_WEST west DOC "west, to tell whether the Zephyr tree is in a west workspace")

# costar's Zephyr module (drivers, the `costar` shield that disables
# native_sim's host-backed devices, and the native_sim/native/64/costar
# board), as a setting for a Zephyr build: ZEPHYR_EXTRA_MODULES=<module>
# inside a west workspace, else ZEPHYR_MODULES=<module>.  Without west,
# Zephyr only honours ZEPHYR_MODULES; inside a workspace that would replace
# west's list.
function(costar_zephyr_module_setting out)
  set(module ${COSTAR_ROOT}/ports/zephyr/module)
  set(in_workspace 1)
  if(COSTAR_WEST)
    execute_process(COMMAND ${COSTAR_WEST} topdir WORKING_DIRECTORY ${COSTAR_ZEPHYR_BASE}
                    RESULT_VARIABLE in_workspace OUTPUT_QUIET ERROR_QUIET)
  endif()
  if(in_workspace EQUAL 0)
    set(${out} ZEPHYR_EXTRA_MODULES=${module} PARENT_SCOPE)
  else()
    set(${out} ZEPHYR_MODULES=${module} PARENT_SCOPE)
  endif()
endfunction()

function(costar_add_zephyr_image name)
  cmake_parse_arguments(ARG "${COSTAR_TIME_OPTIONS}" "APP_DIR;BOARD" "ZEPHYR_ARGS" ${ARGN})
  _costar_time_option(${name} time)
  if(NOT COSTAR_ZEPHYR_BASE)
    message(FATAL_ERROR "costar_add_zephyr_image(${name}) needs COSTAR_ZEPHYR_BASE or ZEPHYR_BASE")
  endif()
  if(NOT ARG_BOARD AND CMAKE_SIZEOF_VOID_P EQUAL 4)
    set(ARG_BOARD native_sim)
  elseif(NOT ARG_BOARD)
    set(ARG_BOARD native_sim/native/64)
  endif()
  if(COSTAR_ZEPHYR_NINJA)
    set(generator Ninja -DCMAKE_MAKE_PROGRAM=${COSTAR_ZEPHYR_NINJA})
  else()
    set(generator "Unix Makefiles")
  endif()

  costar_zephyr_module_setting(module_setting)
  set(module_arg -D${module_setting})

  set(zephyr_build ${CMAKE_CURRENT_BINARY_DIR}/${name}-zephyr)
  set(embedded ${zephyr_build}/zephyr/zephyr.elf)
  set(link_options ${zephyr_build}/costar-link-options.rsp)
  set(link_libraries ${zephyr_build}/costar-link-libraries.rsp)
  set(zephyr_env ZEPHYR_BASE=${COSTAR_ZEPHYR_BASE} ZEPHYR_TOOLCHAIN_VARIANT=host)
  # Always given: the Zephyr build keeps COSTAR_INSTRUMENT in its cache, so an
  # image no longer instrumented must clear it.
  set(instrument -DCOSTAR_INSTRUMENT=)
  set(runner_sources "")
  if(time STREQUAL "INSTRUMENT_KERNEL")
    set(instrument -DCOSTAR_INSTRUMENT=kernel)
  elseif(time STREQUAL "INSTRUMENT")
    set(instrument -DCOSTAR_INSTRUMENT=app)
  elseif(time STREQUAL "YIELD_ON_VOLATILE")
    string(REPLACE ";" "\\;" plugin_includes "${COSTAR_YIELD_PLUGIN_INCLUDES}")
    set(instrument -DCOSTAR_INSTRUMENT=volatile -DCOSTAR_YIELD_PLUGIN_DIR=${COSTAR_YIELD_PLUGIN_DIR}
        "-DCOSTAR_YIELD_PLUGIN_INCLUDES=${plugin_includes}")
  endif()
  if(time)
    set(runner_sources ${COSTAR_ROOT}/ports/common/busy_poll.c)
  endif()
  set(configure_args -G ${generator} -S ${ARG_APP_DIR} -B ${zephyr_build}
      -DBOARD=${ARG_BOARD} -DPython3_EXECUTABLE=${COSTAR_ZEPHYR_PYTHON}
      ${module_arg} -DSHIELD=costar ${instrument} ${ARG_ZEPHYR_ARGS})

  # Configure now, and again whenever these arguments change (Zephyr's own
  # build re-runs its configuration when Kconfig or devicetree inputs change,
  # but cannot know about arguments it is never given again).
  set(args_stamp ${zephyr_build}/costar-configure-args.txt)
  set(previous_args "")
  if(EXISTS ${args_stamp})
    file(READ ${args_stamp} previous_args)
  endif()
  if(NOT EXISTS ${zephyr_build}/CMakeCache.txt OR NOT "${previous_args}" STREQUAL "${configure_args}")
    message(STATUS "Configuring Zephyr image ${name} (${ARG_BOARD})")
    execute_process(
      COMMAND ${CMAKE_COMMAND} -E env ${zephyr_env} ${CMAKE_COMMAND} ${configure_args}
      RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "Zephyr configuration of ${name} failed:\n${output}")
    endif()
    file(WRITE ${args_stamp} "${configure_args}")
  endif()

  # Build the embedded image, then collect the link inputs Zephyr's own
  # runner would have used (e.g. -lstdc++ for C++ applications).
  add_custom_target(${name}_zephyr
    COMMAND ${CMAKE_COMMAND} -E env ${zephyr_env}
            ${CMAKE_COMMAND} -DBUILD=${zephyr_build} -P ${COSTAR_ROOT}/cmake/costar_build_zephyr_embedded.cmake
    COMMAND ${COSTAR_ZEPHYR_PYTHON} ${COSTAR_ROOT}/cmake/costar_nsi_link_options.py ${COSTAR_ZEPHYR_MAKE}
            ${zephyr_build}/zephyr/NSI/nsi_config ${link_options} ${link_libraries}
    BYPRODUCTS ${embedded} ${link_options} ${link_libraries}
    COMMENT "Building Zephyr application ${name}"
    USES_TERMINAL)

  costar_link_zephyr_image(${name} ${zephyr_build} ${COSTAR_ZEPHYR_BASE} SOURCES ${runner_sources})
  add_dependencies(${name} ${name}_zephyr)
endfunction()

#   costar_link_zephyr_image(<name> <zephyr build dir> <zephyr base> [SOURCES <file>...])
#
# The image <name>: a Zephyr native_sim build's embedded image
# (zephyr/zephyr.elf) linked with costar's runner (and SOURCES: busy_poll.c
# for images with INSTRUMENT and the like), plus the link inputs
# Zephyr's own runner would have used, in costar-link-options.rsp and
# costar-link-libraries.rsp (made from zephyr/NSI/nsi_config by
# costar_nsi_link_options.py).  The caller makes sure all three are built
# first.  Used by costar_add_zephyr_image(), and inside Zephyr builds for
# the native_sim/native/64/costar board (ports/zephyr/module).
function(costar_link_zephyr_image name zephyr_build zephyr_base)
  cmake_parse_arguments(ARG "" "" "SOURCES" ${ARGN})
  set(embedded ${zephyr_build}/zephyr/zephyr.elf)
  set(link_options ${zephyr_build}/costar-link-options.rsp)
  set(link_libraries ${zephyr_build}/costar-link-libraries.rsp)
  # The runner: costar's, plus upstream's host trampolines (libc wrappers
  # that ztest and some drivers call).
  add_library(${name} MODULE
    ${embedded}
    ${COSTAR_ROOT}/ports/zephyr/runner.c
    ${zephyr_base}/scripts/native_simulator/common/src/nsi_host_trampolines.c
    ${COSTAR_ROOT}/ports/common/image_stub.c
    ${ARG_SOURCES})
  set_source_files_properties(${embedded} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
  target_include_directories(${name} PRIVATE ${COSTAR_ROOT}/include)
  target_compile_definitions(${name} PRIVATE COSTAR_BUSY_POLL_DONE=costar_busy_poll_done)  # in runner.c
  _costar_link_as_image(${name})
  target_link_options(${name} PRIVATE @${link_options})
  target_link_libraries(${name} PRIVATE -Wl,@${link_libraries})
  set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS ${link_options} ${link_libraries})
  # Only costar's runner and stub: Zephyr builds the embedded image itself.
  costar_optimize_by_default(${name})
  costar_instrument(${name})
endfunction()
