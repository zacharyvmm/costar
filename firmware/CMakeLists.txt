# Test firmware: plain FreeRTOS, Zephyr and ThreadX applications, and bare metal.
set(freertos_config ${CMAKE_CURRENT_SOURCE_DIR}/freertos_config)

# The same application with two send periods: a 1-tick period exercises the
# idle-loop halt, a 3-tick period exercises tickless idle.
foreach(period 1 3)
  costar_add_freertos_image(freertos_ping_pong_${period}
    SOURCES freertos_ping_pong/main.c
    CONFIG_DIR ${freertos_config}
    DEFINITIONS SEND_PERIOD_TICKS=${period})
endforeach()

costar_add_freertos_image(freertos_link_node
  SOURCES freertos_link_node/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_thermostat
  SOURCES freertos_thermostat/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_errno
  SOURCES freertos_errno/main.c
  CONFIG_DIR ${freertos_config})

# Zephyr test firmware (needs a Zephyr tree; see cmake/CostarFirmware.cmake).
if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_ping_pong
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_ping_pong)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_uart_flash
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_uart_flash)
endif()

costar_add_freertos_image(freertos_kernel_probe
  SOURCES freertos_kernel_probe/main.c
  CONFIG_DIR ${freertos_config})

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_entropy
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_entropy)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_gpio
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_gpio)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_can
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_can)
  costar_add_zephyr_image(zephyr_can_fd
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_can
    ZEPHYR_ARGS -DCONFIG_CAN_FD_MODE=y)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_i2c
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_i2c)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_spi
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_spi)
  costar_add_zephyr_image(zephyr_spi_nvs
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_spi
    ZEPHYR_ARGS -DCONFIG_NVS=y)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_adc_pwm_eeprom
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_adc_pwm_eeprom)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_net
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_net)
  # Without RX queues the stack processes a packet in net_recv_data()'s
  # caller (costar,eth's RX thread, not its ISR); assertions check that.
  costar_add_zephyr_image(zephyr_net_rx_inline
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_net
    ZEPHYR_ARGS -DCONFIG_NET_TC_RX_COUNT=0 -DCONFIG_ASSERT=y)
endif()

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_ztest
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_ztest)
  costar_add_zephyr_image(zephyr_stack_overflow
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_stack_overflow)
  # A busy loop that a timer interrupt ends: the application instrumented, or
  # the kernel too.
  costar_add_zephyr_image(zephyr_busy_loop
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_busy_loop
    INSTRUMENT)
  costar_add_zephyr_image(zephyr_busy_loop_kernel
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_busy_loop
    INSTRUMENT_KERNEL)
  costar_add_zephyr_image(zephyr_watchdog
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_watchdog)
endif()

costar_add_freertos_image(freertos_busy_loop
  SOURCES freertos_busy_loop/main.c
  CONFIG_DIR ${freertos_config}
  INSTRUMENT)

# CPU time: a control task's deadlines, met or missed depending on the
# machine's speed.  The kernel's work costs time too; time is charged every
# 10 blocks, finely enough to see it (the tests compare it with
# freertos_deadline_app, where only the application is instrumented).
foreach(variant "" _app)
  if(variant STREQUAL "")
    set(instrument INSTRUMENT_KERNEL)
  else()
    set(instrument INSTRUMENT)
  endif()
  costar_add_freertos_image(freertos_deadline${variant}
    SOURCES freertos_deadline/main.c
    CONFIG_DIR ${freertos_config}
    DEFINITIONS INCLUDE_xTaskDelayUntil=1 COSTAR_POLL_BLOCKS=10
    ${instrument})
  # Unrolled (as Clang does), the work would be a few times fewer blocks.
  target_compile_options(freertos_deadline${variant} PRIVATE -fno-unroll-loops)
endforeach()

# The same busy loop without INSTRUMENT: it never ends (the CLI's timeout test).
costar_add_freertos_image(freertos_busy_loop_plain
  SOURCES freertos_busy_loop/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_memory_bug
  SOURCES freertos_memory_bug/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_stall
  SOURCES freertos_stall/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_stack_overflow
  SOURCES freertos_stack_overflow/main.c
  CONFIG_DIR ${freertos_config})

costar_add_freertos_image(freertos_watchdog
  SOURCES freertos_watchdog/main.c
  CONFIG_DIR ${freertos_config})

# Consoles (costar run --console, pty bridges): an echo and the Zephyr shell.
costar_add_freertos_image(freertos_echo
  SOURCES freertos_echo/main.c
  CONFIG_DIR ${freertos_config})

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_shell
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_shell)
endif()

# Images that report their data model: ILP32 in a 32-bit build, LP64 otherwise.
costar_add_freertos_image(freertos_data_model
  SOURCES freertos_data_model/main.c data_model/data_model.c
  CONFIG_DIR ${freertos_config})
target_include_directories(freertos_data_model PRIVATE data_model)

if(COSTAR_ZEPHYR_BASE)
  costar_add_zephyr_image(zephyr_data_model
    APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_data_model)
endif()

# An image on costar.h alone, without a port of costar's: its own reset vector and ISR.
add_library(bare_probe MODULE bare_probe/main.c ${PROJECT_SOURCE_DIR}/ports/common/image_stub.c)
target_include_directories(bare_probe PRIVATE ${PROJECT_SOURCE_DIR}/include)
_costar_link_as_image(bare_probe)
costar_optimize_by_default(bare_probe)
costar_instrument(bare_probe)

# ThreadX.
costar_add_threadx_image(threadx_kernel_probe SOURCES threadx_kernel_probe/main.c)
costar_add_threadx_image(threadx_stack_overflow SOURCES threadx_stack_overflow/main.c)

# No RTOS: a loop in main(), and interrupt handlers.
costar_add_bare_image(bare_superloop SOURCES bare_superloop/main.c)

# The busy loops again with YIELD_ON_VOLATILE, where its compiler plugin can be built.
costar_yield_plugin(yield_plugin)
if(yield_plugin)
  costar_add_bare_image(bare_flags SOURCES bare_flags/main.c YIELD_ON_VOLATILE)
  costar_add_freertos_image(freertos_busy_loop_volatile
    SOURCES freertos_busy_loop/main.c
    CONFIG_DIR ${freertos_config}
    YIELD_ON_VOLATILE)
  # Zephyr's host toolchain is GCC, whatever compiler this build has.
  if(COSTAR_ZEPHYR_BASE AND CMAKE_C_COMPILER_ID STREQUAL "GNU")
    costar_add_zephyr_image(zephyr_busy_loop_volatile
      APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/zephyr_busy_loop
      YIELD_ON_VOLATILE)
  endif()
endif()
