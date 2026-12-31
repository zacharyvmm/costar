# costar architecture

costar runs unmodified RTOS firmware (FreeRTOS, Zephyr, ThreadX) and firmware
without an RTOS deterministically, in virtual time, on a single host thread. It
can run many machines side by side.

The previous implementation is at
[zacharyvmm/costar_legacy](https://github.com/zacharyvmm/costar_legacy). §11
explains why costar was restarted, and §14 maps legacy's features onto this
one.

**Status**

| Part | State |
|---|---|
| Virtual CPU, firmware images, World loop | implemented |
| FreeRTOS port | implemented |
| Zephyr runner | implemented (twister runs ztest suites on costar: `native_sim/native/64/costar`) |
| ThreadX port | implemented |
| Bare-metal images | implemented |
| Devices, wires, plants | implemented |
| Device models (parts on a bus, answered on the host) | implemented (I2C registers, I2C EEPROM, SPI NOR flash) |
| Target binaries (Arm, RISC-V ELF files) beside images built for the host | implemented: RISC-V and Cortex-M cores (§15), STM32 (§16), nRF52 (§18) and RP2040 boards (§20). Eight systems other than Zephyr run on them unmodified (§19) |
| Scenarios, CLI, trace output (filters, JSON lines, Perfetto), overrides and sweeps | implemented |
| Sessions, gRPC server | implemented |
| Python client, pytest plugin | implemented |
| Debugging with GDB (breaks at a time or trace record, RTOS threads) | implemented |
| Zephyr drivers for costar devices | implemented (UART, flash, entropy, GPIO, CAN, watchdog, I2C, SPI, ADC, PWM, EEPROM, Ethernet) |
| Host bridges (UDP, TCP, pty, TAP), consoles | implemented |
| Expectations, power cycling, frame-matched faults, busy-loop preemption, session clones | implemented |
| Thread stack checks against the RTOS's declared sizes | implemented |
| CPU time for instrumented code, at a per-machine speed | implemented (opt-in) |
| Busy loops on volatile and atomic memory (`YIELD_ON_VOLATILE`) | implemented (opt-in; a compiler plugin) |
| Watchdog devices that reboot unfed firmware | implemented |
| STM32 boards at register level, for target binaries (§16) | implemented (F401, F405/F407, F411, F429, F446, F072, F091, F103, F303, G071, G0B1, G474, L073, L432, L476, WB55 without its radio) |
| nRF52 boards at register level (§18), and radio between machines (§6) | implemented (nRF52840, nRF52832; Bluetooth LE, IEEE 802.15.4) |
| Several cores in one chip (§15) | implemented, for cores of one architecture |
| Raspberry Pi Pico at register level (§20) | implemented (RP2040, without USB) |
| 32-bit (ILP32) builds of engine and images | implemented |
| Hosts other than Linux: macOS and Windows | implemented, but for Zephyr images and QEMU guests; tested only as §13 says |
| Releases: install tarball, container image, GitHub Action, dev container | implemented (Ubuntu 24.04; x86_64, and arm64 except the container image) |

## 1. The core idea: costar is a virtual CPU

Each RTOS runs on costar through its normal, upstream port contract. costar
never patches RTOS sources and never makes scheduling decisions.

```
  firmware image (one shared object per build)
  ┌──────────────────────────────────────────────────────────────────────┐
  │ application + unmodified RTOS kernel                                 │
  │ RTOS port:  ports/freertos | ports/zephyr | ports/threadx            │
  │ ports/common/image_stub.c   implements costar.h via a function table │
  └───────────────────────────────┬──────────────────────────────────────┘
                                  │ costar_host table + this machine's pointer
  ┌───────────────────────────────┴──────────────────────────────────────┐
  │ Machine = FiberCpu (fibers, IRQ lines, timers, Image) + Devices      │
  └───────────────────────────────┬──────────────────────────────────────┘
  ┌───────────────────────────────┴──────────────────────────────────────┐
  │ World = machines (+ wires, plant) sharing one clock and one Trace    │
  └──────────────────────────────────────────────────────────────────────┘
```

**Kinds of CPU.** What runs a machine's firmware is behind one interface,
`Cpu` (`src/costar/cpu.hpp`). The world drives every kind through it, and
`Machine` picks one of the first two by looking at the firmware file. The third
is made for it (`World::add_machine(MakeCpu)`), as any other kind would be:

| | `FiberCpu` (`fiber_cpu.*`) | `TargetCpu` (`target/target_cpu.*`) | a QEMU guest (`qemu/guest_cpu.*`, §17) |
|---|---|---|---|
| Runs | an image built for the host (above) | an ELF file for Arm or RISC-V, on a board (`target::System`) | Linux, QNX or anything else QEMU boots, in a process of its own |
| Time | firmware takes none (§2) | one cycle per instruction; the CPU has a clock of its own | 1 ns (or a multiple) per instruction; a clock of its own |
| Runs | at the world's instants | ahead of the world, to a horizon (§8) | as target binaries |
| Devices | the scenario's (`devices = [...]`) | the board's peripherals that face outside | the scenario's, each one of QEMU's |
| Snapshots | no (sessions replay) | yes | no (sessions replay) |
| Variables by symbol | yes | yes, and by address | no |
| Stopping at a symbol | no (use GDB) | yes | no |
| Stack checks, stall limit, CPU speed | yes | no: an error in a scenario | no: an error in a scenario |

What a kind can't do throws an error that says so (`Cpu::throw_unsupported`).
The rest of this section to §5 is about images built for the host.

## 2. Execution model: an infinitely fast CPU

This is the same model Zephyr's `native_sim` uses.

1. Firmware runs only inside `FiberCpu::run()`. Virtual time does not move while it
   runs.
2. The RTOS decides everything about threads. To switch, the port calls
   `costar_thread_switch(next)`, and the CPU trampoline resumes `next`.
3. When the RTOS has nothing to run, its idle path calls `costar_cpu_halt()`
   (WFI). The World then takes over.
4. The World moves time to the earliest event: a timer, the end of a busy
   period, and later wire deliveries and plant ticks. Due timers raise IRQ
   lines, and a raised IRQ wakes a halted CPU.
5. Interrupts are delivered at **interrupt points**:
   - when `costar_cpu_halt()` returns;
   - during `costar_cpu_poll()`, at the time each one is raised;
   - when `costar_irq_unlock()` re-enables interrupts;
   - in `costar_irq_pend()`, which raises a line from software, if interrupts
     are enabled.

   Each pending IRQ runs the port's ISR entry on the current thread, as
   hardware does. If any ISR asks for a switch, costar then calls the port's
   context-switch function, the equivalent of PendSV on Cortex-M.
6. `costar_cpu_poll(cost)` keeps the CPU busy for `cost` of virtual time. An
   interrupt that becomes due meanwhile runs at its time, and may switch
   threads. The rest of the busy time follows when the thread runs again, so
   time spent in ISRs and other threads comes on top. With interrupts masked
   they wait for `costar_irq_unlock()`. Instrumented busy loops use it.
   `costar_cpu_work(blocks)` does the same for a number of basic blocks, at
   the machine's speed.

**CPU time (opt-in).** By default, code takes no time, so ISR latency, a
missed deadline or a starved watchdog can never show. Code built with
`INSTRUMENT` or `INSTRUMENT_KERNEL` (§5) takes time instead: each basic block
costs its machine's time per block, 10 ns unless the scenario says otherwise
(`cpu = { ns_per_block = 12.5 }`, §7; `Machine::set_block_ps`). Then a task
whose work is too slow misses its deadline, and an ISR that runs long delays
everything below it. `tests/scenarios/deadline.toml` runs one control task on
a fast and a slow CPU: the first meets every 2 ms deadline, the second misses
them. It's a model, not a cycle count:
- Every basic block costs the same, wherever it is and whatever it does.
- How many blocks some code is depends on the compiler and its flags (an
  unoptimized build has about twice as many as `-O2`; sanitizers add more).
  So a run is deterministic for a given build, but its times can differ
  between builds. Scenarios that depend on them are best checked with
  expectations (`deadline.toml` is), not golden traces.
- Time is charged every 1000 blocks (`COSTAR_POLL_BLOCKS`, a compile
  definition of the image), so it moves in steps of 10 µs at the default
  speed. An interrupt runs at its own time within a step, but the code it
  interrupts sees time only move from step to step.
- Code that isn't instrumented (the port, costar's runner and drivers, libc)
  takes no time.

**Busy loops on shared memory (opt-in).** `YIELD_ON_VOLATILE` (§5) makes only
the application's volatile and atomic loads take time, one basic block's each.
Code that computes stays free, and `while (!flag) {}` ends when an interrupt
or another thread sets `flag`. A compiler plugin counts the loads
([`ports/common/yield_plugin`](../ports/common/yield_plugin)), and time is
charged every 64 of them (`COSTAR_POLL_LOADS`), so interrupts arrive in such a
loop at steps of 640 ns at the default speed.

| | default | `YIELD_ON_VOLATILE` | `INSTRUMENT` |
|---|---|---|---|
| `while (!flag) {}`, `flag` volatile or atomic | hangs | ends | ends |
| Spin lock, `__atomic_*` or `__sync_*` | hangs | ends | ends |
| `for (;;) {}`, or a loop with only a compiler barrier or inline assembly | hangs | hangs | ends |
| Computing takes time | no | no | yes |
| Needs | nothing | the compiler's plugin headers | nothing |

**Stalls and hangs.** Firmware that keeps running without letting time pass
would stop the world. There are two ways to do that, and costar catches both:
- **A stall:** a loop that makes costar calls, such as switching threads,
  polling a register or taking a lock. Every firmware call passes through
  `Machine::count_call()`. If a machine makes more than the stall limit at one
  instant (default 1,000,000, about 0.1 s of wall-clock time), costar stops
  its CPU, as `costar_cpu_stop()` does, and records `stall`. The world goes
  on, and `costar run` and `costar test` fail with the machine's name and the
  time. It's deterministic: the same firmware stalls at the same point every
  run. A scenario can change the limit with `stall_limit`, where 0 means no
  limit (`World::set_stall_limit`).
- **A hang:** a loop that makes no calls at all (`while (!flag) {}`) never
  gives control back, so only another thread can notice it. `--timeout-s N`
  gives each scenario a wall-clock budget. When it runs out, `costar run`
  writes the trace so far and exits with status 1. `costar test` fails that
  scenario and goes on with the others (§7). The budget is real time, not
  processor time: scenarios that run at once share the processors. `costar
  test` runs one that got too little of them again, alone (§7).

Both are bugs on costar's CPU, though not always on hardware. The fix is the
same either way: wait on an interrupt, delay, or build the code with
`YIELD_ON_VOLATILE` or `INSTRUMENT` (§5).

**Thread stacks.** Each thread runs on a host stack of at least 64 KiB,
because host code needs more stack than a microcontroller. A task that
overflows its stack on the target would therefore run on, and the RTOS's own
checks can't help: they look at the stack the RTOS allocated, which no thread
runs on (as in the upstream Posix port). So costar checks each thread against
the stack size its RTOS gave it:
- **Declared sizes.** The FreeRTOS port passes each task's size to
  `costar_thread_new()` in target bytes: `usStackDepth` words of
  `configCOSTAR_STACK_WORD_BYTES` (default 4, as on Cortex-M). The Zephyr
  runner learns it when the thread starts, from a helper in costar's Zephyr
  module (`CONFIG_COSTAR_THREAD_INFO`, on by default, which turns on
  `CONFIG_THREAD_STACK_INFO`), and passes it to `costar_thread_describe()`.
  Both ports also pass thread names. A thread whose size is unknown (each
  CPU's boot thread) isn't checked, and neither is a Zephyr thread whose
  limit doesn't fit the 64 KiB host stack it already runs on (declared sizes
  over about 26 KiB, with the default allowance).
- **The limit** is `declared × allowance + extra` bytes, by default
  `2 × declared + 8 KiB`. A scenario can change it, or switch the check off,
  for all machines or one (`stack_check`, §7; `World::set_stack_check`).
- **The check.** costar paints each new stack, and keeps a 512-byte painted
  canary just past the limit. Whenever the thread hands control to the CPU's
  trampoline (it switches threads, halts, polls, or makes a costar call that
  does host work, such as tracing), costar checks the canary, which takes
  constant time. If the canary is gone, costar stops the CPU, as for a stall:
  a `stack` record (`parser used 33040 bytes, 10240 allowed`), and
  `costar run` and `costar test` fail with the thread, its use and its limit.
  The thread stops at its first costar call after the overrun. It's
  deterministic for a given build.
- **Canaries jumped over.** A thread can skip its canary (a big buffer it never
  writes, then a call below it). Its whole stack is scanned when it's freed,
  when its machine powers off, and at the end of `costar run` and
  `costar test`, which catches it then.
- **High-water marks.** `costar run --stacks` reports every live thread's use
  at the end of the run, and `Inspect` (§10) shows it.
- **RTOS markers.** The lowest 64 bytes of a host stack don't count as use.
  An RTOS told about the host stack (`costar_thread_stack()`) may mark its
  base: with `CONFIG_ARCH_POSIX_UPDATE_STACK_INFO`, Zephyr's
  `CONFIG_STACK_SENTINEL` writes a word there. FreeRTOS's
  `configCHECK_FOR_STACK_OVERFLOW` patterns lie in the stack the kernel
  allocated, which no thread runs on.
- **Host work stays off thread stacks.** costar's own work for a firmware call
  (tracing, logging, register writes, frames, creating threads) runs on the
  host stack, through the trampoline, as a system call switches to a kernel
  stack. So the check doesn't depend on how the trace is consumed: `run`,
  which streams it, and `test`, which doesn't, agree. The Zephyr runner prints
  console lines without `vsnprintf()` for the same reason.

What a thread uses on costar isn't what it uses on the target, so the check
has an allowance, and it catches gross overruns (a big buffer on a small
stack, runaway recursion), not a task a few hundred bytes over:
- x86-64 frames are bigger than Cortex-M ones (8-byte pointers, return
  addresses and saved registers, 16-byte alignment), and debug, sanitizer and
  coverage builds are unoptimized.
- ISRs run on the stack of the thread they interrupt. On a Cortex-M they'd
  run on the main stack. Zephyr's ISRs run there on stock native_sim too.
- AddressSanitizer adds redzones. FreeRTOS's idle task uses about 1.4 KiB
  normally and 6 KiB under ASan. With ASan's fake stacks
  (`detect_stack_use_after_return`), address-taken locals live off the
  stack, so an overrun can be missed, but never invented.
- Zephyr's native_sim defaults are small, since its own runner ignores stack
  sizes: ztest's main thread gets 512 bytes and uses 2.5 KiB (5.5 KiB under
  ASan).

The defaults were chosen so that none of costar's test firmware trips the
check, with room to spare: at the end of costar's test scenarios, the fullest
thread has used 27% of its limit in a normal build and 60% under ASan.
Tighten the check per machine where the firmware's own stack use is what
matters.

## 3. The C ABI

Firmware sees [`include/costar.h`](../include/costar.h):

| Area | Functions |
|---|---|
| CPU | `costar_now`, `costar_cpu_init(isr, switch_context)`, `costar_cpu_halt`, `costar_cpu_poll`, `costar_cpu_work(blocks)`, `costar_cpu_stop(status)` |
| Interrupts | `costar_irq_lock`, `costar_irq_unlock`, `costar_irq_pend(irq)`; lines 0 to 255 (`COSTAR_IRQ_LINES`) |
| Timers | `costar_timer_set(irq, at)`, one-shot |
| Threads | `costar_thread_new`, `costar_thread_switch`, `costar_thread_free`, `costar_thread_stack`, `costar_thread_describe` (name, stack size) |
| Observability | `costar_trace(label, value)`, `costar_log(text, length)` for console text |

Virtual time is `uint64_t` nanoseconds.

A port that uses a line outside the range stops costar with a message: it is
a bug in the port, not something firmware can recover from. `IrqSet` and
`IrqTimers` (`src/costar/irq.hpp`) keep the pending lines and the earliest
timer, so a step looks at what is pending or armed, not at every line.

Devices come in three shapes. The board (set up by the host) names each one
and gives it an IRQ line. Firmware finds a device with `costar_dev(name)` and
its IRQ with `costar_dev_irq(dev)`.

| Shape | Covers | Firmware functions |
|---|---|---|
| **Channel**: frames in and out | UART, CAN, Ethernet, BLE HCI, SPI, I2C | `costar_chan_send`, `costar_chan_recv`. An arriving frame raises the device's IRQ. |
| **Registers**: u32 values by index | GPIO, ADC, PWM, sensors, entropy | `costar_reg_read`, `costar_reg_write`. A value changed by the host raises the IRQ. |
| **Memory**: bytes; erased bytes read 0xFF | flash, EEPROM, block devices | `costar_mem_size/read/write/erase` |

A **watchdog** is a registers device that resets its machine unless firmware
feeds it in time (§6). Its registers are `COSTAR_WDT_CTRL` (write 1 to start
it, 0 to stop it), `COSTAR_WDT_TIMEOUT` (microseconds), `COSTAR_WDT_FEED` (any
write feeds it) and `COSTAR_WDT_RESETS` (how many times it has reset the
machine).

Devices are plain data (`src/costar/devices.*`). Behaviour lives elsewhere:
wires move frames between machines, plants model the physical world, and
machines run their watchdogs, and device models answer for the parts on a bus
(§6).

Protocols that need more than raw frames have a small header of their own:
[`include/costar_i2c.h`](../include/costar_i2c.h) lays out an I2C transfer
as a request frame and its reply, and
[`include/costar_spi.h`](../include/costar_spi.h) a SPI transaction as
request frames and their replies (§6). Zephyr's drivers speak them, and
FreeRTOS firmware can use them with `costar_chan_send/recv`.

| Frame | Layout |
|---|---|
| I2C request | target address (2 bytes, big-endian; `0x8000` marks a 10-bit one), a tag, then each message: flags (`1` read, `2` stop, `4` restart, as Zephyr's), length (2 bytes), a write's data |
| I2C reply | the address and tag, a status (`0` ACK, `1` address NACK, `2` data NACK, `3` malformed request), then the data read, in message order |
| SPI request | chip select, a tag, flags (`1` select first: a new transaction; `2` deselect after), the number of bytes to clock (2 bytes, big-endian), how many received bytes to return (2 bytes), then the bytes to send (the rest are `0x00`) |
| SPI reply | the chip select and tag, a status (`0` OK, `1` malformed request), then the bytes received, as many as asked for |

Frames start with the address or chip select, so a wire fault's
`match_hex` picks one part's traffic. The tag lets a controller drop a reply that comes after it
gave up waiting.

### How an image reaches its machine (`include/costar_host.h`)

Each image is linked with `ports/common/image_stub.c`. That stub implements
every `costar_*` function by calling through a `costar_host` function table,
passing a `machine` pointer.

Right after loading an image, costar calls `costar_image_attach(&table, machine)`.
Every loaded copy has its own globals, so every copy forwards to its own
machine.

The table starts with its version (`COSTAR_HOST_VERSION`). An image built for
another version doesn't load, with a message that says so: rebuild it.

Each image also exports a reset vector, `costar_image_reset()`, provided by
its RTOS port. costar runs it on the CPU's first thread:
- The FreeRTOS port's reset vector calls the application's `main()`.
- The Zephyr runner's boots Zephyr. A Zephyr image has its own `main()`, the
  application's, so `main` can't be the entry point.

The result is no thread-locals, no "active machine" stacks, and no global
state in the engine. Debuggers need one list, because they can only find
what something global points to: `costar_debug_worlds`
(`src/costar/debug.*`) lists Worlds, as `_r_debug` lists loaded objects.
A World never touches it. Hosts that want their Worlds debugged list them
explicitly, each with a `DebugEntry` that lives no longer than its World:
`costar run` and `costar test` list theirs, and costar-grpc lists its
sessions' (`Session(..., debuggable)`). The engine never reads the list
([DEBUGGING.md](DEBUGGING.md#how-it-works)).

## 4. Firmware images and multiple machines

An image is a shared object containing the application, the kernel, the port
and the stub. It's built with `costar_add_freertos_image()`,
`costar_add_zephyr_image()`, `costar_add_threadx_image()` or, without a kernel,
`costar_add_bare_image()` in
[`cmake/CostarFirmware.cmake`](../cmake/CostarFirmware.cmake). A version script
([`ports/common/image.map`](../ports/common/image.map)) exports only
`costar_image_reset` and `costar_image_attach`, so all internal references
bind inside the image.

`Image` (`src/costar/image.cpp`) loads a **private copy** of the file per
machine, using a temporary file and `dlopen(RTLD_LOCAL)`
(`LoadLibrary` on Windows). It does this because the loader returns the
already-loaded object for a file it has seen. Two
machines running the same firmware therefore get two independent kernels,
with no snapshotting of kernel statics.

`tests/freertos_test.cpp` checks this. A mutation that loads the original
file directly makes the two-copies test abort.

On Linux, the copy has only what the loader maps (the ELF headers and the
`PT_LOAD` segments), and holes for the rest, which is mostly debugging
information. It's deleted as soon as it is loaded. Code that opens its own
image's file while it loads, to read a section that isn't mapped, finds
zeros there. ASan builds and debuggers get a whole copy.

**libc's hidden state.** The host's libc is one library for the whole
process, so a function that keeps state would share it between machines, and
between a run and the next one: `rand()` would draw other numbers after a
reset, a seek or a clone. `ports/common/image_libc.c`, which `image_stub.c`
includes, gives each image its own version of those that firmware uses. They
start afresh whenever the machine boots, since each boot loads a new copy of
the image.

| Functions | In an image |
|---|---|
| `rand`, `srand`, `rand_r`, `random`, `srandom`, `drand48` and its family | per image, with the numbers glibc gives (on Windows, where `RAND_MAX` is 32767, their low 15 bits) |
| `strtok`, and the buffers of `gmtime`, `localtime`, `asctime`, `ctime` | per image |
| `time`, `clock`, `gettimeofday`, `clock_gettime`, `timespec_get` | the virtual clock: 1970-01-01 at time 0 |
| `localtime`, `ctime_r`, `mktime` | UTC, whatever the host's time zone |
| `tzset`, `timezone`, `tzname`, and `%s`, `%z` and `%Z` in `strftime` | UTC too (named `GMT`) |
| `getrandom`, `getentropy`, `arc4random` and its family, `rand_s` | numbers that differ between machines and between resets, as a noise source's would, but not between runs |
| `setlocale` | only `"C"` and `"POSIX"` |
| `initstate`, `setstate` | not supported: the machine stops with a message |

On Windows, `image_libc_windows.h` adds the names that MinGW-w64's headers
turn some of these calls into. The definitions are weak, so an application's
own `rand()` wins.

What isn't covered is still the host's: state such as `getopt()`'s, the
environment, `/dev/urandom`, C++'s `std::random_device`, and `wcsftime()`'s time
zone. In `costar test` it at least doesn't pass from one scenario to the next,
because each has its own process (§7).

## 5. RTOS adapters

### FreeRTOS: `ports/freertos/{port.c, portmacro.h}`

This has the shape of the upstream `ThirdParty/GCC/Posix` port. The application
keeps its own `FreeRTOSConfig.h`.

| Port contract | costar implementation |
|---|---|
| `pxPortInitialiseStack` | `costar_thread_new`, with the task's stack size in target bytes (§2). The handle is stored at the top of the task stack and found through the TCB's first member, as the Posix port does. The task's thread names itself when it starts. |
| `portYIELD` | `vTaskSwitchContext()`, then `costar_thread_switch` to the task FreeRTOS chose. Inside a critical section the switch is deferred to the section's end (PendSV semantics). |
| critical sections, interrupt masks | `costar_irq_lock/unlock`, with a nesting count |
| tick interrupt | a one-shot timer on `configCOSTAR_TICK_IRQ` (default 0), re-armed by the tick ISR. The ISR catches up on missed ticks. |
| other interrupts | `vPortSetInterruptHandler(irq, handler)`. Handlers use the normal `...FromISR` APIs and `portYIELD_FROM_ISR`. |
| `portSUPPRESS_TICKS_AND_SLEEP` (tickless idle) | Halt until the next timeout. With no timeout at all, halt with the tick timer off, so a quiescent machine generates no events. |
| `portCLEAN_UP_TCB` | `costar_thread_free`, which discards the deleted task's stack |
| a task function that returns | `configASSERT( pdFALSE )`, as in the upstream ports. Without `configASSERT`, the task is deleted (or, without `INCLUDE_vTaskDelete`, the machine stops). |
| `configCONTROL_INFINITE_LOOP()` | See below. |

The idle hook: FreeRTOS only calls the port from idle when it can sleep for 2+
ticks. Otherwise the idle loop spins, and on a cooperative CPU time would
never advance. `configCONTROL_INFINITE_LOOP()` is evaluated once per idle-loop
iteration, so the port uses it to yield to other idle-priority tasks and then
halt until the next interrupt. It skips the halt when the previous iteration
already did a tickless sleep.

Nothing in the kernel is patched, and applications make no costar calls apart
from `costar_trace`. `firmware/freertos_ping_pong` is a plain FreeRTOS app. Its
trace shows real preemption: the higher-priority receiver records "received n"
before the sender records "sent n".

`firmware/freertos_kernel_probe` checks the port against the FreeRTOS
behaviours costar_legacy got wrong: tasks created at runtime (with their
parameter), static tasks, software timers, a task that returns (a failed
assertion, not a silently stopped CPU), an IRQ raised inside a critical
section (it runs at unmask, and the task it wakes preempts), an IRQ between
ticks (it runs on arrival), deleting a blocked task, and a failed
`configASSERT` (the test config traces it and stops the machine).

**Busy loops and CPU time.** On an infinitely fast CPU a busy loop
(`while (!ready) {}`) never lets time pass, so it stops the world.
`costar_add_freertos_image(... INSTRUMENT)` compiles the application's
sources with `-fsanitize-coverage=trace-pc`.
[`ports/common/busy_poll.c`](../ports/common/busy_poll.c) then counts basic
blocks, and every 1000 calls `costar_cpu_work()`, which charges them at the
machine's speed (§2) and lets interrupts in. So the tick and device
interrupts preempt the loop (`tests/scenarios/busy_loop.toml`), and the
application's work takes time. `INSTRUMENT_KERNEL` also instruments the
kernel and the heap, so the kernel's work costs time too, in tasks and in
the tick ISR. Device ISRs are application code. The port is never
instrumented: it stands for the hardware. GCC and Clang both support the
flag. Uninstrumented code can call `costar_cpu_poll()` itself, and be
interrupted during it.

`YIELD_ON_VOLATILE`, instead of either, compiles the application's sources with
a plugin for GCC ([`gcc.cc`](../ports/common/yield_plugin/gcc.cc)) or Clang
([`llvm.cpp`](../ports/common/yield_plugin/llvm.cpp)). Before each volatile or
atomic load, it inserts

```c
if (--costar_loads_left <= 0) costar_loads_spent();   /* in busy_poll.c */
```

The plugin runs after the compiler's optimizations, so it doesn't get in their
way, and a function without such loads compiles to the same instructions as
without it (CoreMark's lists, matrices and state machine do, with GCC 15 and
Clang 21). CMake builds the plugin when it configures
([`cmake/CostarYieldPlugin.cmake`](../cmake/CostarYieldPlugin.cmake)), for the
compiler in use, since a plugin works only in the version it was built for.
That needs the compiler's plugin headers. If they are missing, configuring
stops with the package to install, and suggests `INSTRUMENT`. With GCC and
`-flto`, the pass runs only if the link has the `-fplugin` option too, which
costar doesn't add. `tests/scenarios/yield/` has a loop of each kind.

Requirements on the app's config:
- `configNUMBER_OF_CORES` 1;
- `INCLUDE_xTaskGetIdleTaskHandle` 1, which is the port's default when unset;
- `configUSE_TICKLESS_IDLE` 1 is recommended.

### ThreadX: `ports/threadx/{tx_port.h, tx_costar.c}`

`costar_add_threadx_image()` builds the application with ThreadX's `common/src`,
unmodified, and this port. An application's settings go in its `tx_user.h`
(`CONFIG_DIR`). The source is `COSTAR_THREADX_DIR`, or a pinned release that
CMake downloads and checks against its hash the first time an image needs it.
An installed costar brings the one it was built with.

| Port contract | costar implementation |
|---|---|
| `_tx_thread_stack_build` | `costar_thread_new`, with the thread's stack size (§2). The handle is in the thread's control block (`TX_THREAD_EXTENSION_0`). |
| `_tx_thread_schedule`, `_tx_thread_system_return` | `costar_thread_switch` to `_tx_thread_execute_ptr`, or `costar_cpu_halt` while there is none. They start and save the thread's time slice, as every port does. |
| `TX_DISABLE`, `TX_RESTORE`, `tx_interrupt_control` | `costar_irq_lock/unlock`. A posture is the key. |
| context save and restore | around each handler: `_tx_thread_system_state`, then a switch if ThreadX chose another thread and preemption is allowed |
| the timer interrupt | a one-shot timer on `TX_COSTAR_TICK_IRQ` (default 0), re-armed by the tick's ISR, `TX_TIMER_TICKS_PER_SECOND` times a second |
| other interrupts | `tx_costar_irq_connect(irq, handler)`. Handlers are plain functions. |
| deleting or resetting a thread | `costar_thread_free` |

A `ULONG` is 32 bits on every host, as on an MCU: tick counts wrap where they do
on the target, and queue messages have the target's size. In a 64-bit build, a
pointer therefore doesn't fit in a thread's or timer's `ULONG` argument. An
application that passes one needs a 32-bit build (§13).

`tests/scenarios/threadx_kernel.toml` shows a queue, preemption, priority
inheritance, a timer, time slices, a UART echo and the end, reset, deletion
and termination of threads. Of ThreadX's own regression suite, 97 of the 98
tests that build pass on this port. The other
(`threadx_thread_basic_execution_test`) passes a pointer through a `ULONG`,
and crashes. Two don't build, because they replace parts of ThreadX's own port.
The suite isn't part of costar's tests.

### No RTOS: `ports/bare/{costar_bare.h, bare.c}`

Bare-metal firmware can use `costar.h` directly. `costar_add_bare_image()` adds
what startup code has on a microcontroller: a reset vector that calls `main()`,
and a vector table, `costar_bare_attach(irq, handler)`. Handlers run on
`main()`'s stack with interrupts off. When `main()` returns, the CPU stops with
its value.

`costar_bare_wait_until(condition)` is the safe way to sleep. Checking a flag and
then halting with interrupts on can lose a wake-up: the interrupt comes between
the two. The macro checks with interrupts off, and a halt returns as soon as an
interrupt is pending, whether or not it can run yet. `firmware/bare_superloop`
is an example.

### Zephyr: an unmodified native_sim build, with costar as the runner

Zephyr's `native_sim` board already splits firmware into two parts:
- the *embedded image*: kernel, application, board and arch code. An ordinary
  native_sim build leaves it as the relocatable object `zephyr/zephyr.elf`.
- a *native simulator runner*, linked in afterwards.

[`ports/zephyr/runner.c`](../ports/zephyr/runner.c) is a runner implemented on
`costar.h`. `costar_add_zephyr_image()` runs the application's normal Zephyr
build, then links `zephyr.elf` with `runner.c` and `image_stub.c` into an
image. Zephyr is not patched, needs no extra Kconfig, and keeps its generated
headers inside its own build.

The board is `native_sim/native/64` (LP64) in a 64-bit costar build, and the
32-bit `native_sim` (ILP32, like the MCUs Zephyr targets) in a 32-bit one
(§13): an image must have the word size of the program that loads it.
`BOARD` overrides it.

Three details of the build:
- The image is linked with the extra inputs Zephyr's own runner would have
  used, read from the build's `zephyr/NSI/nsi_config` (for example
  `-lstdc++` for C++ applications, and `-m32` on `native_sim`).
- The embedded image must be position independent, since images are shared
  objects. Zephyr compiles `native_sim/native/64` with `-fPIC` itself; for
  `native_sim`, costar's module adds it.
- The Zephyr build is reconfigured whenever the helper's arguments change.

The image leaves 38 functions and one variable undefined (Zephyr v4.5.0); the
runner provides all of them:

| Interface | costar implementation |
|---|---|
| `nct_*` threads | `costar_thread_new/switch/free`. A thread that aborts itself is freed once it has switched away. When a thread starts, the runner passes its declared stack size to `costar_thread_describe` (§2); `nct_thread_name_set` passes its name. |
| `nce_*` CPU | Boot runs Zephyr on the reset thread. `nce_halt_cpu` = `costar_cpu_halt`. Wake-up is costar's job. |
| `hw_irq_ctrl_*` interrupt controller | The upstream model (masks, lock, priorities). costar's IRQ lines 0–31 are Zephyr's IRQs. When the CPU wakes, raised lines become pending, and the board's `posix_irq_handler()` runs Zephyr's ISRs and any context switch. |
| `hwtimer_*` timer | The tick one-shot is a costar timer on IRQ 0. The busy-wait "wake at" timer uses its own line and raises no Zephyr IRQ. |
| `nsi_simu_time` | Zephyr reads it directly (µs). It's refreshed whenever the CPU wakes. |
| `nsi_print*`, `nsi_exit` | `costar_log` (console lines, printed with `"%s"`, skip `vsnprintf`); exit runs the image's cleanup (`ON_EXIT` native tasks), then `costar_cpu_stop` |
| `nsi_host_*` (libc trampolines) | upstream's own `nsi_host_trampolines.c`, linked into the image |

The test app's console output matches stock native_sim's (`zephyr.exe`) line
for line, at the same virtual times.

ztest suites run unmodified. `tests/scenarios/zephyr/ztest.toml` runs one of
kernel primitives (semaphores, mutexes, message queues, delayable work,
timers, aborting a thread). Its output and timing match stock native_sim's,
and ztest ends the run with the suite's result: `stop 0`.

Zephyr's timer core never disarms its compare: with no timeouts it arms one
far in the future. So an idle Zephyr machine is halted, not quiescent, and
`World::run()` will skip ahead to that far timeout.

**Zephyr drivers** ([`ports/zephyr/module`](../ports/zephyr/module)) are an
out-of-tree Zephyr module. `costar_add_zephyr_image()` adds it to every image,
together with its `costar` shield. That's added code, not a patch.
- `costar,uart` puts a channel behind Zephyr's UART API (polling and
  interrupt-driven).
- `costar,flash` puts a memory behind the flash API.
- `costar,gpio` puts a registers device behind the GPIO API: register 0 holds
  the input levels (from the host or a plant), register 1 the outputs, and
  host changes raise edge-triggered pin interrupts. On a `[[gpio]]` wire (§6),
  register 2 has the pins that it drives, which it writes before any output.
- `costar,can` puts a channel behind the CAN API, classic and FD. A CAN frame
  is a channel frame that starts with its big-endian ID, so frame-matched
  wire faults pick frames by ID. On a `[[can]]` bus it reports the controller's
  state and error counters, bus-off and recovery, as other CAN drivers do.
- `costar,i2c` puts a channel behind the I2C controller API: each
  `i2c_transfer()` is one request frame (`include/costar_i2c.h`), and the
  calling thread blocks on a semaphore until the reply's IRQ, or the bus's
  transfer timeout. A NACK or a timeout is `-EIO`. The shield turns
  native_sim's `i2c0` into one (channel `i2c0`, IRQ 12), so applications put
  their parts on `&i2c0` as on a real board, and Zephyr's own sensor and
  EEPROM drivers run against device models
  (`tests/scenarios/zephyr/i2c.toml`: `ti,tmp112` and `atmel,at24`).
- `costar,spi` puts a channel behind the SPI controller API: a
  `spi_transceive()` is a transaction on the chip select of the device's
  `reg`, in frames of at most `CONFIG_COSTAR_SPI_FRAME_SIZE` bytes
  (`include/costar_spi.h`), each blocking until its reply. `SPI_LOCK_ON`
  and `SPI_HOLD_ON_CS` work as Zephyr specifies. A failed transceive
  releases its chip select at once, since the far side may still have it
  active (a lost reply), and `spi_release()` retries if that fails, so a
  part never acts on a command late. The shield turns
  native_sim's `spi0` into one (channel `spi0`, IRQ 13), and Zephyr's own
  `jedec,spi-nor` driver runs against a `spi-nor` model
  (`tests/scenarios/zephyr/spi.toml`, and `spi_nvs.toml`, where NVS keeps
  a boot count across the MCU's resets).
- `costar,entropy` is a deterministic entropy source: a pseudo-random
  generator seeded from an optional registers device named `entropy`
  (registers 0 and 1). The shield declares it as `zephyr,entropy`, so
  `sys_rand_get()`, networking and Bluetooth have entropy, and a run draws the
  same numbers every time. `tests/scenarios/zephyr/entropy.toml` seeds
  machines apart.
- `costar,wdt` puts a watchdog device behind Zephyr's watchdog API
  (`wdt_install_timeout`, `wdt_setup`, `wdt_feed`, `wdt_disable`). It has one
  timeout, in whole milliseconds, with no window and no callback: expiry
  always reboots the machine. Pausing while the CPU sleeps isn't supported:
  the watchdog counts whether firmware runs or waits, as on a target. The
  shield declares it, as `watchdog0`, on the device named `wdt`, and without
  that device its calls return `-ENODEV`. `tests/scenarios/zephyr/watchdog.toml`
  feeds it, then hangs, and is rebooted.
- `costar,adc` puts a registers device behind the ADC API: register n holds
  channel n's raw sample, from the host or a plant. A conversion takes no
  virtual time; sequences with an interval sample on a kernel timer, each at
  its own virtual time (Zephyr's `adc_context.h`, as in-tree drivers do).
- `costar,pwm` puts a registers device behind the PWM API: each channel's
  period, pulse and polarity are three registers, written when they change,
  so the trace shows the output as `reg` records and plants read the duty
  cycle.
- `costar,eeprom` puts a memory behind the EEPROM API: byte-writable, with no
  erase. Memory survives power cycles, so EEPROM contents do too.
- The shield declares the ADC, PWM and EEPROM nodes, disabled, on devices
  named `adc`, `pwm` and `eeprom`; an application enables the ones it uses.
  `tests/scenarios/zephyr/adc_pwm_eeprom.toml` runs a dimmer: a knob on the
  ADC sets a lamp's PWM duty, and a reset keeps the EEPROM.
- `costar,eth` puts a channel behind Zephyr's Ethernet driver API: each
  channel frame is one Ethernet frame (no FCS or padding, as on a TAP
  interface). Its ISR queues arriving frames for the driver's RX thread,
  which hands them to the stack: the stack may process a packet in that
  call and take mutexes (`CONFIG_NET_TC_RX_COUNT=0`), which an ISR can't.
  The link is up from the start, and without a MAC address in devicetree the address is
  random, which `costar,entropy` makes reproducible.
  - Zephyr's own network stack then runs on costar unchanged: its RX
    thread, work queues and timers are ordinary Zephyr threads and timeouts
    on virtual time.
  - `tests/scenarios/zephyr/net.toml` runs two machines with the same image.
    Their static IPv4 addresses come from their EEPROMs and their MAC
    addresses from their entropy seeds. They ARP, ping and exchange UDP
    datagrams; `net_loss.toml` drops a ping on the wire, and the stack's
    timeout runs in virtual time. `net_rx_inline.toml` runs the image
    built without RX queues, with assertions, to the same trace.
  - native_sim's offloaded host sockets stay unused, and the native TAP
    driver stays disabled. A `tap` bridge connects a `costar,eth` channel
    to a Linux TAP interface instead
    ([`examples/zephyr/tap_bridge.toml`](../examples/zephyr/tap_bridge.toml)).
- Their ISRs are Zephyr ISRs on costar IRQ lines (3–31).
- `costar_thread.c` isn't a driver: it gives the runner each thread's
  declared stack size (§2). It's compiled inside the Zephyr build, where the
  thread structure is visible, and exported with native_sim's own
  `NATIVE_SIMULATOR_IF`.
- The shield disables native_sim's host-backed devices (PTY UARTs, file-backed
  flash and EEPROM, host RNG, SDL, TAP, …), which need Zephyr's own runner.

**Busy loops and CPU time** work as for FreeRTOS:
`costar_add_zephyr_image(... INSTRUMENT)` instruments the application (the
Zephyr build's `app` library), and `INSTRUMENT_KERNEL` also Zephyr's `kernel`
library. `YIELD_ON_VOLATILE` applies to the application. costar's module adds
the flags inside the Zephyr build, since it knows the targets, and the runner
links `busy_poll.c`. When instrumented code
lets interrupts in, the runner raises them in its interrupt controller and
then runs Zephyr's ISRs at once, through `nsif_cpu0_irq_raised_from_sw()`,
unless Zephyr has locked interrupts. That's the path upstream's controller
model takes for an interrupt raised by software. It also refreshes
`nsi_simu_time`, which Zephyr reads directly. `tests/scenarios/zephyr/busy_loop.toml`
spins until a timer ISR ends the loop, with each kind of instrumentation.

Only the embedded part of the Zephyr build is built: `zephyr_pre0`, or
`zephyr_pre1` when `CONFIG_USERSPACE` or `CONFIG_DEVICE_DEPS` adds a link
stage. Zephyr's own runner executable can't link an image that uses costar
drivers, and costar doesn't use it. `costar_link_zephyr_image()` links the
image.

**twister.** Zephyr's test runner runs a native_sim build's
`zephyr/zephyr.exe` and reads its console. The module therefore adds a
board target, `native_sim/native/64/costar`
([`boards/costar`](../ports/zephyr/module/boards/costar/native_sim_costar)).
It's a variant added to native_sim by a board extension, so it is
native_sim, with `CONFIG_BOARD_NATIVE_SIM` and all, plus the costar shield:
- **Devicetree:** native_sim's devicetree plus the shield's overlay.
- **Configuration:** the shield's settings, and `CONFIG_BUILD_OUTPUT_EXE`
  off, so Zephyr's own runner isn't linked.
- **The build:** the module's
  [`costar_zephyr_exe.cmake`](../ports/zephyr/module/costar_zephyr_exe.cmake)
  makes `zephyr/zephyr.so`, the image, linked by
  `costar_link_zephyr_image()` in a small CMake project of its own
  (`cmake/zephyr_image`), because Zephyr's CMake project can't build shared
  objects. It also writes a one-machine scenario that expects `stop 0`.
- **`zephyr.exe`** is a script: `costar run <scenario> --format console`
  (§7). Standard output carries the console, so twister's ztest harness
  reads it as it reads native_sim's, and the run's exit status is ztest's
  verdict. It runs in virtual time, as fast as it can, so timer-heavy suites
  take no longer than their work. The trace isn't kept: `costar run
  zephyr/costar.toml` shows it, for the same run.
- **The shield's devices.** The scenario has no devices, so the shield's
  `costar,i2c` and `costar,spi` controllers (`i2c0`, `spi0`) and its
  watchdog have nothing to talk to: the board's `twister.yaml` doesn't
  claim I2C or SPI support. Suites that need devices need a scenario of
  their own (`costar_add_zephyr_image()` and `costar run`).

Nothing in Zephyr or in twister is patched. Upstream suites pass:
`kernel.semaphore`, `kernel.mutex`, `kernel.message_queue` and
`kernel.timer` (231 test cases); see the module's README for more.

## 6. Wires, plants and host events

- **Wires** (`src/costar/wires.*`) connect channel devices. A frame sent by one
  endpoint reaches every other endpoint, so a two-endpoint wire is a link and
  a larger one is a bus. A wire has:
  - a latency;
  - an optional speed in bits per second (frames then take time to send);
  - `shared_medium` for a bus that carries one frame at a time (otherwise only
    each sender's frames are serialised);
  - endpoints that differ: a scenario that lists one twice is refused, here and on
    every bus and medium below;
  - faults that drop, corrupt, delay or duplicate frames, or flip bits in them:
    all those sent in a time window, only those that start with given bytes (a
    CAN ID, say), or each with a `probability`. A delayed frame can arrive after
    later ones. On a UART's wire (`byte_stream`), `noise`, `framing`, `parity`,
    `break` and `overrun` reach the receiver as such: STM32's USARTs, Nordic's
    UART and UARTE and the 16550 set the bits of their status registers, and
    Zephyr's driver reports them through `uart_err_check()`.

  What chance picks is a hash of the wire's `seed`, its endpoints, the sender and
  how many frames that has sent. So a run is repeatable, and traffic elsewhere
  changes nothing. `[[sweep]]` over `wire.1.seed` tries others.

  To a machine that runs ahead (§8), a wire with no latency and no
  transmission time delivers at the next multiple of the **quantum** (1 µs;
  `World::set_quantum`, `quantum_us` in a scenario) after the frame was sent,
  not at once. Every other machine still gets it at once. A device can ask for a
  shorter quantum on its wires (`DeviceSpec::quantum`): the SPI controllers of the chips
  in `boards/` do, 50 ns, since a request and its answer have to cross the wire within
  a data frame. Two busy boards that such a wire joins run in slices of 50 ns: two Picos take
  twice as long as with a microsecond. A longer `latency_ns` of the wire, up to half a data frame's
  time, makes them faster again.
- **Radio** (`src/costar/radio.*`, a scenario's `[[radio]]`) is a wire that is the
  air between channel devices. A frame ([`costar_radio.h`](../include/costar_radio.h))
  is one transmission, sent when its preamble starts: the PHY, the frequency, the
  power, the address and the bits. The medium passes it to every other radio, less
  the path loss between the two, and can lose or corrupt it there with a
  probability. The receiver decides the rest, since only it knows its frequency,
  mode and addresses, and whether it was listening:
  - It hears packets of its own PHY, frequency and address that are strong enough
    for it when they start.
  - Two transmissions at once spoil the one that isn't strong enough, which can be
    both: a packet needs 7 dB over another on its channel, while one on the next
    channel may be 4 dB stronger, and further away 30 dB or more. These are the
    figures of a real receiver.
  - Bluetooth LE at 1 and 2 Mbit/s and coded, IEEE 802.15.4, and Nordic's own
    modes have their own air times, down to the preamble and the coding.

  A receiver first learns of a transmission after the medium's latency (16 µs), and
  acts on it when its address has passed, at least 24 µs after it started. So the
  latency doesn't change what firmware sees, and gives machines that run ahead
  (§8) time to do so. Loss is a hash of the medium's seed, the sender's count of
  transmissions and the two ends, so a run is repeatable, and a change to one pair
  of radios leaves the luck of the others as it was.
- **GPIO wires** (`src/costar/gpio_wires.*`, a scenario's `[[gpio]]`) connect pins:
  of STM32, Nordic, RP2040 and SiFive ports, of images' GPIO devices, and single registers
  such as a part's output. The level is what the drivers say, and low if they
  disagree, which is a `contention` record; if nobody drives, the pull resistors
  decide, on the wire and in the chips, and again low wins. An `open_drain` pin only
  pulls low, and so does one whose chip is configured that way. A wire can `invert`,
  take a `delay`, and `bounce` as contacts do. It can be the reset pin of machines
  (`resets`): while it is low they are held in reset, and then they start as from
  their button.
  - One rule decides, `stronger()` in `devices.hpp`, and nothing is counted twice. A
    port tells the wire what it does to its pins (`PinDrive`), and is told what
    all the *others* do to them, with its strength: 0 or 1 is a driver, 2 nothing,
    3 and 4 a resistor to low and high (`Level`). It puts the two together
    (`PinsOutside` in `target/pins.hpp`). So all ports on a wire read the same level,
    but for one that drives against another driver, which reads its own.
  - The pull of a pin that only listens (`to`) counts too, unless the wire inverts:
    then something stands between the two.
  - Edges arrive at their exact time, also between machines that run ahead, if the
    wire has a delay; without one (or with one of 0) each arrives a quantum after it
    was made, so edges that are close together stay in order and as far apart.
  - A register that was never written drives nothing, so a first 0 counts: it pulls
    the wire low. Without power nothing drives. Then a part's registers drive as
    before, and firmware's when it writes them again.
  - What a pin hears is a `set` record of its port, as from any other input. A
    wire with a `name` records its own levels too (`pin`).
- **LIN buses** (`src/costar/lin.*`, `[[lin]]`) join UARTs with a node of costar's:
  a passive machine with the bus's name. It commands on a schedule, answers headers
  with the responses it was given, and checks everybody's frames: `lin` records have
  the identifier, the data, and what was wrong. A byte that its receiver finds
  something wrong with (`framing` and the other faults of a UART's wire) spoils the
  frame, whatever its value. Senders hear themselves, as on the one line. The node's
  channel `send` takes an identifier and sends its header, and data that it answers
  this header with; `respond` takes an identifier and data, for its next answers.
- **CAN buses** (`src/costar/can_bus.*`, `[[can]]`) carry the same frames as a wire,
  bit by bit in what matters: controllers that start together arbitrate, a frame
  takes its stuffed length, and somebody has to acknowledge it. Errors are
  signalled and counted by ISO 11898's rules, to error passive, bus-off and back,
  also while others keep the bus busy. A frame is an error to a controller with
  another bit rate, and one that switches rates to a controller with another data
  rate.
  A controller takes part if it asks to ([`costar_can.h`](../include/costar_can.h)),
  as bxCAN and Zephyr's `costar,can` do; any other channel acknowledges, and its
  frames are sent until they get through. The bus's words to a controller are `can`
  records (`can1 error ack passive tec=128 rec=0`). `corrupt` and `flip` faults are
  errors on the bus, or only what `nodes` see; `drop` is a frame that nobody, or
  none of `nodes`, hears.
- **USB cables** (`src/costar/usb_*`, `[[usb]]`) go from a chip's device controller to
  costar's host, a passive machine with the cable's name. The host does what a
  computer does: it waits, resets the device, reads its descriptors, and configures
  it, with frames at full speed. Packets have their times, and a lost one is sent
  again; a device that has it already acknowledges it, and does nothing else. A
  request that makes a device start an endpoint's toggle again does so in the host,
  also when the test makes it. Its devices are what a test needs of the drivers:
  - `tty`, the serial port of a CDC ACM device: a channel of bytes, like a UART's,
    that a `[[bridge]]` can put on a pty or TCP;
  - `hid`, the reports of a mouse or keyboard, and those sent to it;
  - `disk`, the blocks of mass storage, by SCSI commands;
  - `transfers`, control, bulk and interrupt transfers of the test's own;
  - `port`, registers to pull the cable, suspend the bus, and set the serial port's
    lines and rate ([`usb_host.hpp`](../src/costar/usb_host.hpp) lists them).

  Each transfer is in the trace as a `usb` record, and so is what happens to the
  port. Packets are not, unless the device is on a passive machine: a
  `PythonPart` (§10) can then play it. The host has no isochronous transfers, hubs or
  alternate settings, and there is no low or high speed.
- **Plants** (`src/costar/plant.hpp`) model the physical world. The world steps
  each plant periodically, and the plant reads actuators and writes sensors
  through the machines' devices (`Machine::set_register`, `Machine::deliver`).
- **Device models** (`src/costar/models.*`) are parts on a bus that answer
  the firmware: a model is attached to a channel of a passive machine (its
  bus), the world hands it each frame that arrives there, and it answers by
  sending from that channel. Requests and answers cross wires like any
  frame, with their latency, speed and faults, and appear in the trace as
  `rx` and `tx`. A model keeps its state in devices, usually on the same
  passive machine, so inputs, plants, `Inspect` and the trace (`set`, `mem`,
  `erase`) see it. One model answers for a bus: the I2C bus model runs each
  transfer against the part at its address, and NACKs addresses no part
  answers; the SPI bus model clocks each frame's bytes through the part on
  its chip select, opening and closing transactions as the frame's flags
  say.
  - `i2c-bus` takes only `bus`. Use it to model an empty bus with pull-ups.
    It NACKs every address until you add parts. An unconnected channel
    still gives no reply, so a controller can time out.
  - `i2c-registers`: a part whose registers are a registers device
    (register *n* at register address *n*). A write sets the register
    address (1 or 2 bytes), then writes registers (1–4 bytes each, MSB
    first unless `little_endian`); a read reads from there. A write
    interrupted within the register address (a repeated start, a stop)
    leaves the address as it was. The address
    moves on after each register unless `auto_increment = false`. A sensor
    is one: an input or a plant sets its reading.
  - `i2c-eeprom`: a 24xx EEPROM on a memory device. A write sets the memory
    address (which wraps around the memory, as a part ignores the address
    bits beyond its size; a write interrupted within it leaves the address
    as it was), then buffers data within one page (wrapping around in it);
    the stop writes the page and makes the part busy for `write_time`, when
    it NACKs its address (drivers poll for the end of the write cycle).
    Reads run on through memory. With more memory than its address bytes
    reach, it also answers the following addresses, one per block, as
    24C04–24C16 parts do.
  - `spi-nor`: a SPI NOR flash (the 25-series command set) on a memory
    device of up to 16 MiB. It answers its `jedec_id`, status (WIP, WEL),
    write enable and disable, read, fast read, page program (bits only go
    from 1 to 0; the page wraps), 4 KiB sector, 32 and 64 KiB block and
    chip erase. Programs and erases need write enable, act when chip select
    is released, and keep the part busy for `program_time` or `erase_time`,
    when it ignores everything but status reads. Erases are traced as
    `erase`. There's no SFDP table: Zephyr's driver uses its default,
    `CONFIG_SPI_NOR_SFDP_MINIMAL`, with `jedec-id` and `size` in the
    devicetree.
  - A model's `nack` faults make an I2C part NACK its address during a
    window. Nothing on a SPI chip select reads `0xFF`.

  Neither a model's bus nor its devices may be on a machine that runs ahead:
  put them on a passive machine and wire that to it.

  The bus processes a transfer's messages as the bus would: a message with
  a restart flag, or in the other direction, is a repeated start; one with
  a stop flag ends the transaction (the end of the transfer does too). A
  part's state that isn't a device's (an I2C register pointer, an EEPROM's
  write cycle) lives in the model.
- **Host events** (`src/costar/events.*`) run at virtual times: wire
  deliveries, plant steps, scenario injections. Events at the same time run
  in the order they were scheduled.

- **Power.** `Machine::power_off()` discards the CPU (threads, timers,
  pending IRQs) and unloads the image, so RAM is lost. Frames queued on its
  channels are lost too, and frames that arrive while it is off are dropped.
  Both losses are recorded as `drop`. Registers and memory keep their
  contents: they model sensors and flash. `power_on()` boots a fresh private
  copy of the image. A reboot with downtime is an `off` input, then an `on`
  input later. A machine whose firmware stopped itself (an assertion,
  `nsi_exit`) is still on: `on` does nothing, and `reset` reboots it.
  `Inspect` shows such a CPU as `stopped`, and a powered-off one as `off`.

- **Watchdogs.** When firmware starts a watchdog (`COSTAR_WDT_CTRL` = 1), its
  machine sets a deadline: now plus `COSTAR_WDT_TIMEOUT` microseconds. Each
  feed moves the deadline to now plus the timeout again. A deadline is an
  event of the machine's (`Machine::next_event`), so the world steps to it.
  If the deadline comes first, the machine resets:
  - a `watchdog` record, with the device's name and its reset count;
  - then the same path as a `reset` input, without the `power` records: the
    CPU and the image's RAM are lost, queued frames are dropped, and a fresh
    copy of the image boots.
  - Devices keep their contents, including `COSTAR_WDT_RESETS`, which is
    incremented first, so the new boot can tell why it's running
    (`firmware/freertos_watchdog` boots in safe mode).
  - A reset or power-off stops every watchdog of the machine (`COSTAR_WDT_CTRL`
    reads 0), as most watchdogs do. The firmware starts it again.

  A watchdog keeps counting while the CPU waits, and after firmware has
  stopped itself, so it reboots a machine stopped by an assertion, a stall or
  a stack overrun too. It expires before CPUs run at its instant, so a feed
  due at the deadline is too late. Only firmware's writes start, stop or feed
  a watchdog: the host's (`set_register`, inputs) just change its registers.
  `costar test` doesn't treat a watchdog reset as a failure: a scenario
  expects one (`[[expect.event]] label = "watchdog"`) or forbids it
  (`[[expect.no]] label = "watchdog"`). Firmware that never feeds its
  watchdog reboots forever, so give such a scenario a duration.

- **Host bridges** (`src/costar/host.*`) connect a channel to the real host:
  - **UDP:** each datagram is a frame.
  - **TCP:** listening or connecting, with one of two framings:
    - `length` (the default): each frame has a 2-byte length prefix;
    - `raw`: a byte stream, as a UART is, for `nc` and `telnet`. Bytes from
      the host become a frame each time the world polls (up to 64 KiB), and
      frames go out as they are.
  - **pty:** a pseudo-terminal in raw mode, a byte stream like raw TCP. Its
    path (`/dev/pts/N`) is printed, and a symbolic link can name it.
    Terminal programs (`screen`, `picocom`, `minicom`) attach to it. costar
    holds the terminal's side open too, so a program can leave and attach
    again; output nobody reads is queued up to 1 MiB, then dropped.
  - **Linux TAP:** Ethernet frames.
  - **A stream on file descriptors** (`StreamLink`): `costar run --console`
    puts a channel on standard input and output (§7).

  Frames the firmware sends go out at once; TCP and pty output to a slow peer
  is queued, so a host never stalls the simulation (a console's terminal is
  the exception: costar waits for it). Frames from the host are delivered at
  the current virtual time when the world polls its links. That makes bridges
  **not deterministic**, so they're opt-in:
  - `World::run_realtime(until, stop)` keeps virtual time in step with the
    wall clock and polls host links every millisecond, until `until` or until
    `stop()` says so;
  - real-time sessions run each 1 ms slice once the wall clock reaches its
    end, sleeping in between, and refuse to seek, since host traffic isn't
    recorded;
  - `costar run` runs bridged scenarios in real time;
  - `costar test` skips bridged scenarios.

The trace records, per machine:

| Label | Meaning |
|---|---|
| `tx` / `rx` | a frame sent or received (`<device> <hex>`) |
| `line` | before `rx` or `tx`: what is wrong with a UART's bytes, or a break (`<device> framing`) |
| `pin` / `contention` | a named GPIO wire's level (`<name>=1`), and drivers that disagree |
| `can` | what a CAN bus and a controller tell each other |
| `lin` | a frame on a LIN bus, or what was wrong with it |
| `usb` | a USB transfer (`<address> bulk <endpoint> <status> <data>`), or an event of the port |
| `drop` | a frame lost: to a fault, to or from a machine that is off, or queued when it was switched off |
| `reg` | a firmware register write (`<device>[<reg>]=<value>`) |
| `set` | a register changed by the host or a plant |
| `mem` | memory written by the host (`<device>+<offset> <hex>`, or `<symbol>+<offset> <hex>` for a firmware's variable) |
| `erase` | memory erased by the host (`<device>+<offset>`; the value is the length) |
| `log` | console text |
| `stop` | the CPU stopped |
| `stall` | costar stopped the CPU: too many calls without time passing (§2) |
| `stack` | a thread overran its stack (§2): `<thread> used <n> bytes, <limit> allowed` |
| `power` | the host switched the machine off (0) or on (1) |
| `watchdog` | a watchdog reset the machine (`<device>`; the value is its reset count) |
| `reset` / `panic` | a machine that QEMU emulates reset itself, or reported a panic (§17) |
| other | firmware `costar_trace` calls |

## 7. Scenarios and the `costar` command

A scenario file (TOML; `src/costar/scenario.*`) describes a world. It's parsed
into plain data (`Scenario`), then `build_world()` adds it to a `World`.

```toml
name = "link-nodes"
duration_ms = 30                      # omitted: run until nothing is left
stall_limit = 1000000                 # optional: firmware calls per instant (§2); 0: none
stack_check = { allowance = 2.0, extra_bytes = 8192 }   # optional (§2): these are the defaults; false: off
quantum_us = 1                        # optional (§6, §8): the default

[[machine]]
name = "responder"
image = "freertos_link_node.so"       # omitted: a passive machine
devices = [{ name = "link", kind = "channel", irq = 1 },
           { name = "node", kind = "registers" },
           { name = "log", kind = "memory", size = 64 },
           { name = "wdt", kind = "watchdog" }]   # a registers device with a watchdog's behaviour (§6)
stack_check = { allowance = 3.0 }     # optional: this machine's; unset keys come from the scenario's
cpu = { ns_per_block = 12.5 }         # optional: time per basic block of INSTRUMENTed code (§2); default 10

[[machine]]
name = "sensor"
image = "sensor.elf"                  # a target binary: found by looking at the file
board = "stm32f4_disco"               # a board's name, or a file; its devices are the machine's
translate = "auto"                    # optional: "auto", "wait" or "off" (§15, Translated code)
devices = [{ name = "console", board_device = "usart2" }]   # optional: other names for some

[[machine]]                           # a target binary of several files (§15, Images)
name = "gateway"
images = ["mcuboot.hex",              # instead of image: ELF, Intel HEX, S-record, UF2, uImage,
          { file = "app.signed.bin", address = 0xc000 }]   # or a raw binary, with its address
symbols = [{ file = "boot/zephyr.elf", name = "boot" },    # ELF files for their symbols only
           { file = "app/zephyr.elf", name = "app" }]      # name: tells "app:main" from "boot:main"
board = "nrf52840dk"

svd = "nrf52840.svd"                  # optional: names, reset values and fields of registers, and
unmodelled = "svd"                    #   what those do that no model has: "stop" (default), "warn"
                                      #   or "svd" (§15, Registers without a model)
log_calls = ["bt_*", "k_malloc"]      # optional: these functions' calls in the trace, with their
log_returns = "i2c_transfer"          #   arguments; and what they return; and accesses to
log_accesses = ["uart0", "twi0.SHORTS"]   # peripherals, or registers of one (§15, Hooks)

# A machine may have a [machine.qemu] table instead of an image: §17.

[[hook]]                              # when firmware comes somewhere (§15, Hooks)
machine = "gateway"                   # optional if only one runs a target binary
call = "k_malloc"                     # or a list; or at = "main+0x10", watch = "counter",
                                      #   interrupt = "usart2" or access = "twi0.SHORTS"
name = "no memory"                    # optional: its records' text starts with this
arguments = { size = 64 }             # optional, for call: only with these
skip = 2                              # optional: not the first two that match,
times = 1                             #   and then only one; also from_*, until_*
return = 0                            # optional, for call: it isn't executed but returns this
                                      # also log_return = true (call), registers = { r0 = 5 }
                                      #   (call, at), accesses = "read" or "write" and
                                      #   bytes = 4 (watch, access), log = false

[[wire]]
endpoints = ["initiator.link", "responder.link"]
latency_ms = 2
bits_per_second = 115200              # optional, with bits_per_byte,
byte_stream = true                    # byte_stream and shared_medium
protocol = "uart"                     # optional, for captures: ethernet, can, uart, i2c, spi, other
faults = [{ kind = "drop", from_ms = 5, until_ms = 15 },
          { kind = "delay", delay_ms = 5, match_hex = "52 03" },
          { kind = "flip", bits = 1, probability = 0.01 }]   # also corrupt, duplicate, and on a
                                      #   byte stream noise, framing, parity, break, overrun
seed = 1                              # of what is random

[[gpio]]                              # pins that are connected (§6)
name = "irq"                          # optional: its changes are `pin` records
from = "sensor.gpiob.5"               # what drives it; "machine.device[2]" is a register
to = ["hub.gpio0.11", "hub.gpio0.12"] #   and what listens; or `pins`, which do both:
                                      #   pins = ["a.gpiob.6", { pin = "b.gpio0.4", open_drain = true }]
resets = ["radio"]                    # optional: machines whose reset pin is on it
pull = "up"                           # optional: up, down
invert = false                        # optional, with from and to
delay_us = 1                          # optional
bounce = { time_ms = 2, edges = 5, seed = 1 }   # optional: contacts

[[can]]                               # a CAN bus with arbitration and errors (§6)
name = "body"                         # optional
endpoints = ["ecu.can1", "gateway.can0", "tester.can"]
bits_per_second = 500000
data_bits_per_second = 2000000        # optional: CAN FD
faults = [{ kind = "corrupt", probability = 0.01, nodes = ["ecu.can1"] }]   # drop | corrupt |
                                      #   flip | duplicate; nodes: only for these
[[lin]]                               # a LIN bus, with costar's node on it (§6)
name = "lin1"                         # the node's machine: lin1.send, lin1.respond
endpoints = ["ecu.usart3"]
bits_per_second = 19200               # optional; also checksum = "classic" | "enhanced"
frames = [{ id = 0x10, response_hex = "01 02" }, { id = 0x11, length = 4, every_ms = 10 }]

[[usb]]                               # a USB cable to costar's host (§6)
name = "pc"                           # the host's machine: pc.tty, pc.hid, pc.disk, ...
device = "sensor.usb_otg_fs"
attached = true                       # optional
faults = [{ kind = "drop", probability = 0.001 }]   # drop | corrupt

[[radio]]                             # the air between radios (§6)
endpoints = ["sensor.radio", "watch.radio"]
latency_us = 16                       # optional: at most 24
path_loss_db = 50                     # optional, between any two; with loss (0 to 1), the
loss = 0.1                            #   probability that a transmission isn't heard, and
seed = 1                              #   corrupt, that its CRC is wrong; the seed is of both
links = [{ from = "sensor.radio", to = "watch.radio", path_loss_db = 90, one_way = true }]
                                      # optional: pairs that differ
faults = [{ kind = "drop", from_ms = 5, until_ms = 15 }]   # drop | corrupt, as a wire's; match
                                      #   compares the packet, from its header on

[[input]]                             # host actions at virtual times; exactly one of
at_ms = 0                             #   deliver / send / write (text, or *_hex)
target = "responder.node"             #   register + value
register = 0                          #   power = "off" | "on" | "reset" (target: a machine)
value = 1                             #   symbol + write (target: a machine): a variable; offset too

[[input]]                             # or recorded data ("Recorded data", below)
csv = "drive.csv"
columns = { accel = "board.imu[0]" }

[[model]]                             # a part on a bus that answers the firmware
type = "i2c-registers"                # i2c-bus | i2c-registers | i2c-eeprom | spi-nor | part
bus = "board.i2c"                     # a channel of a passive machine
address = 0x48                        # 7-bit I2C address
registers = "board.tmp112"            # i2c-registers: its registers device;
register_bytes = 2                    #   address_bytes (1), register_bytes (1),
                                      #   little_endian (false), auto_increment (true)
                                      # i2c-eeprom: memory, page_size, address_bytes (1),
                                      #   write_time_* (0)
                                      # spi-nor: chip_select (not address), memory,
                                      #   jedec_id, page_size (256), program_time_*,
                                      #   erase_time_* (0); no faults
                                      # part: described by a file ("Parts described by data")
faults = [{ kind = "nack", from_ms = 5, until_ms = 6 }]

[[plant]]
type = "thermal"                      # a plant linked into the program
period_ms = 50
target = "thermostat.thermo"          # other keys are the plant's parameters

[[bridge]]                            # optional: connect a channel to the host
endpoint = "responder.link"           # (makes the scenario real-time)
kind = "udp"                          # udp (local, remote) | tcp-listen | tcp-connect (address,
local = "127.0.0.1:9400"              #   framing = "length" | "raw") | pty (link) | tap (interface)

[[sweep]]                             # optional: `costar test` also runs every combination
key = "wire.1.latency_ms"             # a --set path (below)
values = [1, 2, 4]                    # or range = [from, to, step] (to included)
                                      # max_runs = 1000 (top level): the most combinations

[expect]
trace = "link_nodes.trace"            # golden trace for `costar test`
trace_machines = ["responder"]        # optional: what the golden covers (any if
trace_labels = ["got_*", "tx"]        #   omitted); also trace_exclude_labels

[[expect.event]]                      # a trace record that must appear
machine = "responder"                 # optional: any machine
label = "got_ping"
value = 3                             # optional: the record's value (a frame's size for rx/tx), or text = "...",
                                      #   or contains = "...", a part of the text
before_ms = 22                        # optional window: after_*, before_* (inclusive)

[[expect.call]]                       # a function that must be called (§15, Hooks)
machine = "gateway"
function = "led_set"                  # or with * and ?
arguments = { on = true }             # optional: some of its arguments, by name or number
returns = 0                           # optional: only a call that returns this counts, once it does
times = 3                             # optional: exactly; 0: never; omitted: at least once
before_ms = 22                        # optional window, as above

[profile]                             # optional: where target binaries' time goes (§15, Profiles)
file = ["cpu.folded", "cpu.json"]     # one or several, next to the scenario
from_ms = 10                          # optional: only this window of time
until_ms = 20

[[expect.no]]                         # a record that must not appear
label = "got_ping"
value = 2
```

Notes on the format:
- Parsing is strict. Unknown keys, wrong types and out-of-range values are
  errors, as are references to missing machines or devices, or to devices of
  the wrong kind. All of them are reported with the file and table at load
  time, not discovered mid-run.
- Times are `<key>_ms`, `<key>_us` or `<key>_ns`.
- Images are looked up next to the scenario, then in `--images` directories.
  A pty bridge's `link` is relative to the scenario too.
- Inputs at time 0 run before machines boot.
- A target binary needs a `board`, and nothing else can have one: a board's name,
  or its file (§16). Boards are looked up as images are, and then among those
  costar ships.
- Models on one bus must be of one kind (I2C or SPI) and answer different
  addresses or chip selects.

**A scenario can extend another**, so that variants and recordings don't repeat
the machines:

```toml
extends = "link_nodes.toml"           # relative to this file
set = ["wire.1.latency_ms=5"]         # optional: changes to it, as --set takes them
duration_ms = 100                     # a key of this file wins
bridge = []                           # an empty list takes the other's away
[[input]]                             # other arrays of tables are added to its own
target = "responder"
power = "reset"
```

Tables merge key by key. The other's name is not taken over, and its files (the
golden trace, CSV files) and images stay relative to it.

**Recorded data.** An `[[input]]` with `csv` plays the columns of a CSV file into
registers: a sensor's, an ADC's, or the quantities of a part.

```toml
[[input]]
csv = "drive.csv"                     # relative to the scenario, with a header
at_ms = 0                             # the file's time 0
time = "t"                            # the column with the time (default: "time")
time_unit = "s"                       # s, ms (default), us or ns
[input.columns]
accel_x = { target = "board.imu[0]", scale = 1000, offset = 0 }
mode = "mcu.adc[2]"                   # the same, as it is
```

Each value becomes an input at its row's time: `value * scale + offset`, rounded
with halves away from zero. An empty field changes nothing, and neither does a
value that is the same as in the row before. Times may not go backwards.

**Parts described by data.** A `[[model]]` of type `part` is an I2C or SPI part
whose registers and behaviour are in a file, with no code to write:

```toml
[[model]]
type = "part"
part = "lis3dh"                       # one that costar ships, or your own file
bus = "board.spi"                     # a channel of a passive machine
chip_select = 0                       # on SPI; on I2C: address (default: the part's own)
device = "board.imu"                  # a registers device of the same machine: what it measures
initial = { x = 0.5 }                 # optional: quantities, in their units
pins = { int1 = "mcu.gpioa.4" }       # optional: its outputs. A GPIO device's pin, or
                                      #   "machine.device[41]", a register that is 1 or 0
faults = [{ kind = "nack", from_ms = 5, until_ms = 6 }]   # I2C only
```

The part is looked up as boards are: beside the scenario, in the `--images`
directories, then among those that costar ships ([`parts/`](../parts)): TMP112
(temperature), SHT31 (humidity and temperature), LPS22HB (pressure), LIS3DH
(accelerometer), DS3231 (clock), ADS1115 (ADC) and TCA9534 (I/O expander). They
are written from their datasheets, and each file's first lines say what it leaves
out. What a part measures is in registers of its `device`, in the units that its
file says, so inputs, CSV files, plants, faults and Python change them. The
device has the part's own registers too, from 0x100 on, where the trace shows
the firmware's writes.

A part's file, with all of its keys:

```toml
name = "TMP112"
on_reset = "start(conversion, 26000)" # statements: at power-on and reset()
on_stop = []                          # at the end of each transaction

[i2c]                                 # one of these, or both
address = 0x48                        # unless the scenario says otherwise
address_bytes = 1                     # of a register's address: 1 or 2
increment = true                      # after each register, to the next: true, false, an
                                      #   expression, or the address bit that asks for it (0x80)
[spi]
read = 0x80                           # the address bit that is set to read
increment = 0x40                      # and address_bytes, as above

[quantity.temperature]                # what it measures: a real number
register = 0                          # of the device, below 0x100
per_unit = 1000                       # what the register counts for one unit
initial = 25
unit = "degrees Celsius"              # for readers

[variable]                            # what the part remembers: 0 an integer, 0.0 a real number
faults = 0

[value]                               # names for expressions, each of names above it
high = "signed(t_high >> 4, 12)"

[register.config]
address = 1                           # or a list of them, for a computed one
bytes = 2                             # 1 (default) to 8, to 4 if it is kept
order = "big"                         # the first byte on the bus; or "little"
reset = 0x60A0                        # what it holds after reset
writable = 0x9FD0                     # the bits that the bus can write (default: none)
fields = { rate = "7:6", sd = 8 }     # config.rate, config.sd in expressions
value = "config | done << 15"         # what it reads as, if not what it holds
ready = "!running(conversion)"        # a read is NACKed until then (I2C)
next = 0                              # the register after it, if not the next address
on_select = []                        # when its address was written
on_read = []                          # once its last byte was read
on_write = "if written & 0x8000: start(conversion, 26000)"   # also `previous`

[timer.conversion]
run = ["if !config.sd: start(conversion, 250000)"]

[fifo.samples]
depth = 32
values = 3                            # in an entry (1)
full = "drop-oldest"                  # or "drop-newest"

[output.voltage]                      # a register of the device that the part sets
register = 4                          #   (a DAC's output, say); per_unit, unit as above
value = "code / 4096.0 * 3.3"

[pin.alert]
level = "tripped == config.pol"       # 0: low
```

Expressions are C's, over 64-bit integers and real numbers. `/` always gives a
real number, and `div(a, b)` divides integers, rounded towards zero. Their types are
checked when the file is read. A register's name is what it holds, and `pointer`
the register that the transaction is at. The functions are `round`, `floor`,
`ceil`, `abs`, `min`, `max`, `clamp`, `div`, `bcd`, `unbcd`, `crc8`, `bits`,
`signed(value, bits)`, `date(year, month, day, hour, minute, second)` in seconds
since 2000 with `year`, `month`, `day`, `weekday`, `hour`, `minute` and `second` of
that, `time_us()`, `running(timer)`, and `count(fifo)` and `front(fifo, n)`.

Statements are `name = expression` (a variable, register or field), `if
expression: statement`, `start(timer, microseconds)`, `stop(timer)`, `push(fifo,
...)`, `pop(fifo)`, `clear(fifo)` and `reset()`. There are no loops, so a part
always answers. Its state is plain data in snapshots (§8). A part that needs more
than this is a C++ model, or one in Python (§10).

**Overrides.** `run` and `test` take `--set KEY=VALUE`, repeatable. Each one
sets a value in the file before it's parsed (`Override`, in
`scenario.*`), so the result is checked as strictly as the file itself. KEY
is a path:

| KEY | Sets |
|---|---|
| `duration_ms`, `stall_limit`, `stack_check`, … | a top-level key |
| `machine.<name>.<key>` | a machine, by name (`machine.<name>.cpu.ns_per_block`, say); a device is `machine.<name>.devices.<name>.<key>` |
| `wire.<n>.<key>` | the n-th wire, from 1, as messages number them |
| `wire.<machine>.<device>.<key>` | the one wire with that endpoint |
| `wire.<n>.faults.<m>.<key>` | a fault's field |
| `radio.<n>.<key>` | the n-th `[[radio]]` |
| `model.<n>.<key>`, `input.<n>.<key>`, `plant.<n>.<key>`, `bridge.<n>.<key>`, `sweep.<n>.<key>` | by position |
| `expect.<key>`, `expect.event.<n>.<key>`, `expect.no.<n>.<key>` | expectations |

- In general, a step is a table's key, or an array's element by position or
  by its `name`. Every step but the last must exist: a table the file
  doesn't have is set whole (`--set 'stack_check={ allowance = 3.0 }'`).
- Setting a time in one unit (`latency_us`) removes the others
  (`latency_ms`).
- VALUE is TOML (`30`, `1.5`, `"text"`, `[1, 2]`, `true`). Anything that
  isn't TOML is a string, so `--set machine.a.image=other.so` works.

**Sweeps.** Each `[[sweep]]` gives a key (a `--set` path) and its `values`,
or a `range = [from, to, step]` that includes `to`. Float ranges are rounded
to the decimals they were written with.
- `test` runs the base configuration (golden and expectations), then every
  combination of the sweeps' values, the last sweep varying fastest. Each
  combination checks the expectations and stalls; the golden applies only
  to the base configuration.
- A failing combination prints the exact command that reproduces it:

  ```
  FAIL link-sweep [wire.initiator.link.latency_ms=3]
    expect.event 1: expected initiator got_pong 2, but it never happened
    reproduce: costar run tests/scenarios/link_sweep.toml --images build/firmware --set wire.initiator.link.latency_ms=3
  ```

- Combinations are named `<scenario> [key=value, ...]` in output, JUnit
  test cases and artifact directories. One ctest still runs a whole
  scenario.
- Every sweep value is parsed when the scenario loads, as is everything
  else. A range needs finite numbers, `from <= to` and a positive step, and
  each value must be above the last (a step too small for the values'
  precision is an error); a range stops as soon as it has more values than
  `max_runs`. More combinations than `max_runs` (default 1000) is an error, not a
  silent cut.
- `run` ignores sweeps: `--set` picks a combination.

A sweep over `costar,entropy`'s seed is a sweep over the input that sets
register 0 of the `entropy` device
([`tests/scenarios/zephyr/entropy_seeds.toml`](../tests/scenarios/zephyr/entropy_seeds.toml)).

The `costar` command (`src/costar/cli.*`):

```
costar run  <scenario.toml> [--images DIR]... [--set KEY=VALUE]... [--until-ms N] [--trace FILE]
            [--realtime] [--timeout-s N] [--stacks]
            [--console MACHINE.DEVICE] [--format text|jsonl|console] [--perfetto FILE]
            [--machine NAME]... [--label LABEL]... [--exclude-label LABEL]...
            [--break-at-ms N] [--break-on [MACHINE:]LABEL[=VALUE]]...
            [--pcap FILE] [--record FILE]
            [--gdb PORT [--gdb-machine NAME]] [--coverage FILE] [--execution-trace FILE]
            [--profile FILE.folded|FILE.json|FILE.txt]... [--profile-from-ms N] [--profile-until-ms N]
            [--profile-shortest-us N]
            [--log-calls [MACHINE:]PATTERN]... [--log-returns [MACHINE:]PATTERN]...
            [--log-accesses [MACHINE:]PATTERN]...
            [--save-state FILE] [--from-state FILE]
costar test <scenario.toml | DIR>... [--images DIR]... [--set KEY=VALUE]... [-j N] [--update]
            [--timeout-s N] [--artifacts DIR [--all-artifacts]] [--junit FILE] [--coverage FILE]
```

`run` writes the trace as the run goes. With `--trace FILE`, it goes into a
file of costar's own, which is renamed into place when the run ends: even a
run that fails or times out leaves its trace so far.

**`test` runs each scenario in a process of its own**, and each combination
of a sweep too, up to `-j N` at once. The default is one per processor that
costar may use, by its CPU affinity and, on Linux, the quotas of its cgroups
(v1 and v2). It is 1 in a cgroup namespace that still shows the mounts from
outside (`unshare -C` alone), where no process can tell which group is its own.
A container can't see every limit it is under, so the count is a guess at how
fast the tests can go, and never decides how they end:
- A scenario that runs out of its `--timeout-s` beside others, that finds no
  room for a thread or for memory, or whose process is killed (as Linux does when
  memory runs out), runs once more, alone. Only that run counts. costar says so
  on standard error, unless that is a full pipe, and halves the number of
  scenarios at once. Firmware that really hangs takes its time twice for that.
- Limits of that second chance: with `--translate wait` and a cold cache, the
  first run can time out while it translates and the second one pass with the
  cache filled, where `-j 1` reports the timeout. `costar translate` fills the
  cache beforehand. A cgroup with `memory.oom.group = 1` loses `costar` itself
  with the scenario that ran out of memory: use `-j 1` there if several don't fit.
- `--timeout-s` takes two threads besides the scenario's own, so that a full
  pipe can't stop it: a `costar test` needs room for five tasks, and a `costar
  run` for three.
- Firmware that crashes fails its scenario only (`crashed with SIGSEGV
  (Segmentation fault)`), and so does a timeout, an `exit()`, a leak that
  LeakSanitizer reports, or a file that doesn't load. The others still run.
- The parent process alone prints results, writes goldens (`--update`) and
  writes the JUnit report, in the order of the scenarios. What firmware
  prints to standard output or error comes just before its scenario's
  result. So all of it is the same whatever `-j` is, except for the times in
  the JUnit report.
- A result is printed once it and every one before it are known.
- Under a debugger, scenarios run one by one in the debugged process, with
  no time budget.

`cli_process_*.cpp` is the only code that starts processes and looks at how they
end: `ProcessPool` runs work in forked children and collects what they send
and print, and `CrashGuard` saves a crashing child's artifacts. Windows has no
`fork()`: there, `cli_process_windows.cpp` starts `costar` again with the same
arguments, and an environment variable tells the new process which one of the
runs is its own. It loads the scenarios itself, so a file that changes in the
middle of a `costar test` can give a run that the parent didn't plan.

`--stacks` reports each live thread's stack use at the end of the run, on
standard error (§2).

`--break-at-ms` and `--break-on` stop a run under a debugger (SIGTRAP) at a
virtual time, or inside the call that records a matching trace record, so
the firmware's frames are on the stack; without a debugger they only say so
([DEBUGGING.md](DEBUGGING.md)).

**Tools for target binaries** (`cli_firmware.*`; §15). A machine that runs one can
be debugged and measured in any scenario:
- **`--gdb PORT`** waits for GDB on `127.0.0.1:PORT`, for the machine that
  `--gdb-machine` names (needed if there are several). While it is stopped,
  virtual time stands still for the whole world. The other machines go on exactly
  as they do without GDB: when they stop, they are where the debugged one is.
  Reverse execution works if everything in the world can be saved (§8).
- **`--coverage FILE`** writes an lcov tracefile. Machines that run the same ELF
  file add up; several ELF files give a file each (`firmware-<elf>.info`). `test
  --coverage` adds up all of its scenarios, in whatever processes they ran.
- **`--execution-trace FILE`** writes what the machine executed, starting again
  with a line at each power-on. Several machines give a file each
  (`firmware-<machine>.txt`).
- **`--profile FILE`** measures where the time goes: collapsed stacks for a flame
  graph (`.folded`), a timeline for Perfetto (`.json`) or tables (anything else).
  `--profile-from-ms` and `--profile-until-ms` narrow it down. The scenario's
  `[profile]` does the same; `test` writes its files into the scenario's artifacts,
  if it keeps any. Neither goes with `--gdb`, which can execute instructions again.
- **`--log-calls`**, **`--log-returns`** and **`--log-accesses`** put the calls of
  functions and accesses to peripherals in the trace, for the machine named before
  the colon or for all. A pattern for all has to match something on one of them. They
  are in a state that `--save-state` writes: a run from there goes on logging, and
  doesn't log twice what its own options ask for again.

An image built for the host doesn't have these: it is debugged in costar's own
process ([DEBUGGING.md](DEBUGGING.md)), and gcov measures it (`COSTAR_COVERAGE`).
An option that needs a target binary says so.

**`--pcap FILE`** captures what the wires carry (`pcap.*`), as pcapng with virtual
times in nanoseconds, for Wireshark. Each wire is an interface, and so is a
bridged channel that is on no wire. A wire's `protocol` says what it carries;
without one, device names do (`eth0`, `can1`). Ethernet and CAN (as SocketCAN)
are decoded by Wireshark, and other frames are `USER0`, as they are. A frame is
there once per wire, when it was sent, also if a fault dropped it then. The air
between radios is two interfaces, one with its Bluetooth LE packets
(`LINKTYPE_BLUETOOTH_LE_LL_WITH_PHDR`) and one with its IEEE 802.15.4 frames, each
at the time its preamble began.

**`--record FILE`** turns a live session into a test. It writes what arrived over
bridges and `--console` as the inputs of a scenario that `extends` the one that
ran, without its bridges, and the trace beside it as its golden. `costar test
FILE` then repeats the session, in virtual time. Frames keep the times they had,
and those that arrived together keep their order. FILE can't be the scenario that runs,
nor end in `.trace`, where the trace goes.

**A run can go on from a file** (`saved_state.*`). `--save-state FILE` keeps the
whole world as it was when the run ended, and the trace so far. `--from-state
FILE`, with the same scenario, begins there: with a later `--until-ms` it goes on
as if it had never stopped, and with `--gdb` it lets you look around first. This is
what `test --artifacts` leaves of a scenario that failed.

- It needs every machine with firmware to run a target binary. The state of an
  image built for the host is in its threads' stacks, which can't move to another
  process; seek and clones replay it instead (§8). Real-time runs with bridges
  can't be saved either, since the other end isn't in the file.
- The file is for the costar that wrote it, on the same kind of computer: it has the
  version of its format (8) and of costar, the byte order and word size, and a
  checksum. Another's is an error.
- It is for a run that would have come to the same point and goes on the same way.
  `fingerprint.*` says what that depends on, and the file has a digest of each part:
  for each machine its devices, its board with all parameters, stubs and SVD
  registers, its firmware as it was loaded (not what the ELF file has by now), and its
  hooks, with those of `log_calls` and `[[expect.call]]`; then the wires, models,
  plants, inputs and quantum. If one differs, the error names it. A digest of each
  machine at power-on finds models of costar that have changed.
- What changes nothing of that isn't in it: names of machines, boards and files,
  `translate`, `protocol`, the duration, expectations, goldens, captures and profiles.
  They may differ. Nor is the debug information of the firmware, by which hooks read
  arguments.
- A session's inputs go along (§10), also when a run that began from a file is saved
  again. A debugger's break (`--break-at-ms`) is no part of the state.
- Overrides are in the file, for the message.

`test` runs each scenario that has a golden trace or expectations. It
compares the trace with the golden file and checks every expectation.
- A mismatch prints a unified diff (`src/costar/diff.*`, Myers' algorithm):
  `-` golden, `+` actual, 3 lines of context, at most 5 hunks of 40 lines
  each.
- `--update` rewrites the goldens; expectations are still checked.
- **Golden filters.** The golden covers what `[expect]`'s `trace_machines`,
  `trace_labels` and `trace_exclude_labels` keep. They work like `run`'s
  filters (below), and `--update` writes the filtered trace. A golden that
  covers only one machine's decisions doesn't churn when an unrelated timing
  changes.

`run` prints the trace and fails if an expectation does.

**Trace output.** What `run` writes can be narrowed and reshaped:
- **Filters** (`TraceFilter`, in `trace.*`): `--machine NAME`, `--label
  LABEL` and `--exclude-label LABEL`, each repeatable. A record is kept if
  it's from one of the machines (any, if none are given), has one of the
  labels (any, if none), and has none of the excluded ones. A label ending
  in `*` matches by prefix (`got_*`). Expectations are still checked against
  the whole trace.
- **`--format console`**: only the machines' console text, as a terminal
  would show it: each `log` record's text on a line of its own, after
  `<machine>: ` if the filter keeps more than one machine, written out line
  by line. It's still a deterministic run in virtual time, unlike
  `--console`'s real-time terminal (below); twister's `zephyr.exe` uses it
  (§5).
- **`--format jsonl`**: a JSON object per line, for `jq` and scripts.
  Machines are named, and a record's text is split into fields:

  ```json
  {"time_ns":5000000,"machine":"host","label":"tx","value":2,"device":"uart","hex":"6869"}
  ```

  - `tx` and `rx` have `device` and `hex`; `drop` and `watchdog` have
    `device`.
  - `mem` has `device`, `offset` and `hex`; `erase` has `device` and
    `offset`, with the length in `value`.
  - `reg` and `set` have `device` and `register`, with the value in `value`.
  - Console text (`log`) is `text`. Bytes that aren't UTF-8 are escaped, so
    every line is valid JSON.
- **`--perfetto FILE`**: Chrome's trace-event JSON, for ui.perfetto.dev and
  chrome://tracing.
  - The scenario is a process, and each machine is a track with an instant
    event per record. Its fields, as in JSON lines, are the event's args.
  - Each register written (`reg`, `set`) is a counter, `<machine>
    <device> [<reg>]`.
  - The file is written as the run goes. One cut short by a timeout still
    opens, because the closing bracket is optional in this format.
  - There are no CPU spans: firmware runs in no virtual time (§2), so a span
    would have no width.

The filters apply to every output.

Real-time runs (bridges, `--realtime`, consoles) end early at the first
SIGINT, SIGTERM or SIGHUP, as if their end time had come: the trace is
written, bridges are closed (a pty's link is removed) and expectations are
checked. A second signal ends the process.

**Consoles.** `run --console machine.device` puts a channel on the terminal,
in real time:
- Bytes from standard input become frames as they arrive. The firmware's
  frames are written to standard output as raw text, without trace prefixes.
  The trace goes only to `--trace FILE`.
- If standard input is a terminal, it's in raw mode for the run: keys go to
  the firmware as typed, Ctrl-C included (as a byte), with no local echo, and
  output still starts a new line at `\n`. **Ctrl-]** ends the run, as in
  telnet. The terminal is restored when the run ends, on a signal, and on a
  `--timeout-s` timeout.
- If standard input ends (a pipe, a file), the run goes on until the firmware
  has been quiet for 1 s, so the answer to the last command gets out.
- If standard output's reader goes (`costar run ... | head`), the run ends:
  SIGPIPE is ignored for the run, so the write fails with EPIPE instead of
  killing costar with the terminal still raw.
- A write to standard output waits while it's full, but a signal still ends
  the run: the wait checks for one every 100 ms, and the rest of the output
  is dropped.
- The scenario's own end (`duration_ms`, `--until-ms`) still applies.
- Input reaches the UART whenever it arrives, even before the firmware
  listens. Zephyr's shell drops input that came before it started, as it
  would on a board, so a script should wait for the prompt.

`firmware/zephyr_shell` (the Zephyr shell on `costar,uart`) and
`firmware/freertos_echo` are console test firmware (`tests/cli/*.toml`).

Plants are compiled code, so the CLI is a library function,
`costar::cli::main(argc, argv, plants)`. `apps/costar/main.cpp` registers the
example `thermal` plant. A project with its own plants (microcar) writes the
same three lines with its own factories. Under `test`, a plant runs in its
scenario's process, so what it leaves in the program's memory is gone
afterwards.

**CI output.** `test` can leave what CI needs to explain a failure:
- **`--artifacts DIR`**: each failing scenario writes `DIR/<scenario>-<hash>/`
  (`--all-artifacts`: every scenario). `<scenario>` is its name, with
  characters other than letters, digits, `-` and `.` as `_`; `<hash>` (12
  hex digits) hashes its file's canonical path and its name. Scenarios whose
  names look alike (`a/b`, `a?b`), or share a name in different files, never
  share a directory, in one run or in ctest processes side by side. The
  scenario's own files from a previous run are removed first; nobody
  else's are.

  | File | Contents |
  |---|---|
  | `trace.txt`, `trace.json` | the whole trace, as text and for Perfetto |
  | `<machine>.console.txt` | each machine's console text (its `log` records, one per line) |
  | `actual.trace` | what the golden would be, filtered: copy it over the golden to accept a change |
  | `diff.txt` | the whole golden diff |
  | `state.costar` | how a failed run ended, for `costar run --from-state`; only where that works (above) |
  | `summary.txt` | the result and every problem: diff, expectations, stalls, stack overruns, or a timeout |

  The traces and console text are written as the run goes. When
  `--timeout-s` runs out, or the firmware crashes, another thread commits
  them, with a `TIMEOUT` or `CRASH` summary that counts the records so far.
- **`--junit FILE`**: a JUnit report.
  - One `<testsuite>` per run, and a `<testcase>` per scenario, whose
    classname is the scenario file's directory.
  - Skipped scenarios (bridges, nothing in `[expect]`) are `<skipped>`.
  - A failure's `message` is its first problem, up to the end of a golden
    diff's first hunk. The body lists every problem and the artifacts'
    directory.
  - Timeouts, crashes and files that don't load are failures too.

**In CI**, `costar_add_scenario_tests()`
([`cmake/CostarScenarios.cmake`](../cmake/CostarScenarios.cmake)) registers
each scenario file as its own ctest, `<prefix>/<name>`, which runs
`costar test` on that file with `--timeout-s`:
- `ctest -j` runs scenarios in parallel.
- Firmware that crashes the process takes only its own scenario down.
- `ctest --output-junit` writes a JUnit report.
- Scenarios that `costar test` skips are reported as skipped.
- A program with its own plants passes its executable as `COMMAND`.
- `ARTIFACTS <dir>` passes `--artifacts`.
- The boards and parts that come with costar are found, also by a `COMMAND` that
  isn't installed beside them.

costar's own tests use it, with artifacts in `build/scenario-artifacts`. CI
uploads the JUnit report, and the artifacts when a test fails.

`tests/scenarios/` has two kinds of scenario:
- costar_legacy's scenarios, ported. Their timings match legacy's goldens,
  except the UART, which now uses the exact 10-bits-per-byte rate.
- Firmware scenarios: link nodes on a link (once with a golden filtered to
  the responder, once swept across latencies) and on a CAN-style bus with a
  fault window, and the thermostat with the thermal plant.
- With Zephyr enabled, also `tests/scenarios/zephyr/`.
- `tests/scenarios/data_model/`: what images report about their data model,
  ILP32 or LP64. Only the build's own is registered (§13).

## 8. Engine flow

The engine is three levels deep from `World::run_until` to firmware.

```cpp
// src/costar/world.cpp (simplified)
Time World::advance(Time limit) {
  while (const std::optional<Time> next = next_event_time()) {
    const Time at = *next;
    if (at >= limit) break;
    if (step_due(at)) take_step(at);   // step(): what the world does at this time, or
                                       // step_ahead(): routes what machines ahead sent then
    else run_ahead(at, limit);         // machines with a clock of their own
  }
}

void World::step(Time at) {
  run_due_events();         // deliveries, plant steps, inputs: device state and IRQs
  run_models();             // device models answer the frames delivered to them
  for (id : active_) run(); // each awake CPU due now runs until it halts or polls
  for (id : active_) route_outputs(machine);   // frames the firmware sent go onto wires
}

// src/costar/fiber_cpu.cpp — the trampoline; no scheduler
Cpu::State FiberCpu::run(Time) {
  while (state_ == State::Awake) {
    running_->context = jump_fcontext(running_->context, running_).fctx;
    switch (request_.kind) {
      case Request::Switch: running_ = request_.next; break;   // the RTOS chose
      case Request::Halt:   state_ = State::Halted; break;
      case Request::Poll:   state_ = State::Busy; busy_until_ = now_ + request_.cost; break;
      case Request::Exit:   state_ = State::Exited; break;
    }
  }
  return state_;
}

// On the firmware's thread.  A busy CPU also wakes for an interrupt.
void FiberCpu::poll(Time cost) {
  Time left = cost;
  do {
    const Time from = now_;
    yield({Request::Poll, nullptr, left});
    left -= now_ - from;
    deliver_interrupts();
  } while (left > 0);
}
```

**Who is next.** The world doesn't look at every machine to find the next
event. Three trees (`next_events.hpp`) hold, per machine, when it next runs at
the world's instants, runs ahead, and sent a frame that isn't routed yet.
Whatever is done to a machine reports it as touched, and only touched machines
are asked again. So a step costs what the machines due in it cost: with 1,000
machines waking at different times, 0.6 µs instead of 97 µs.

**Running ahead.** A CPU with a clock of its own would be slow if it stopped
at every event of the world. It runs to its **horizon** instead: the earliest
time anything outside could reach it (`World::horizon_of`, `lookahead.*`).
That is the first of:
- the end of the run, and 1 ms from now;
- the next event for this machine, and the next for every machine (plant
  steps, host actions);
- for each machine whose frames can reach it, over any number of wires: when
  that machine can next act, plus the shortest time a path from there takes
  (latencies, and the transmission of the shortest frame). Its own come back, too:
  as answers, or directly where a wire has an echo, as a LIN bus does;
- for a path that takes no time: the next multiple of the quantum (§6), or of a shorter
  one that one of its own wires has: whichever comes first;
- for the nodes of a CAN bus: the bus's next turn, such as the end of an
  arbitration. Other machines may be past that already, so a turn runs none of them.

Everything the machine does carries the time of the instruction that did it.
A frame it sent is routed when the world gets to that time. Trace records are
held back until nothing earlier can come, so the trace, and what a sink
streams, is in time order; within one time, machines that run ahead are in id
order.

What this guarantees:
- Nothing ever arrives in a machine's past: a delivery, an input or a plant
  step at time t is seen by the first instruction that starts at or after t.
- A run doesn't depend on how it was cut up. Slices, `run_to()`, breakpoints
  and snapshots at any point give the same trace and state
  (`tests/target/world_test.cpp` does this to random worlds).
- The quantum is part of the result, for wires that take no time: another
  quantum is another run. Horizons aren't.
- Worlds whose machines all run images built for the host never use any of
  this, and run as they always have.

**Exact points.** `World::steps()` counts what the world did, not how far
machines ran ahead. A `Position` (steps, time, how far ahead) names a point
exactly, and `run_to(position)` finds it again. `run_to_breakpoint()` stops
where one machine is about to execute an address, with no other machine that
runs ahead past that time. Such a stop is part of the position until that machine
goes on: hooks there have been told, so an input given at the stop finds them the
same way when the run is replayed.

**Snapshots.** `World::save()` holds the clock, wires, plants, models,
devices, held-back records and every CPU's state. It works if each part can
(`can_save()`): a world with an image built for the host can't, nor can one
whose plant doesn't implement `state()`. Host actions still due aren't saved,
as they are code: the restoring world schedules them again, and
`skip_action()` keeps the places of those that are gone.

`Trace` keeps each record as it was made. A register write is the most
frequent one, and its text (`gpio[1]=1`) is made from the device, register
and value only when something reads it (`TraceText`): an output or a
golden. Records are kept in blocks (`TraceRecords`), so a trace of
millions isn't moved as it grows.

Threads use Boost.Context's `fcontext` primitives on
`protected_fixedsize_stack`s. Each stack is at least 64 KiB, with room past
its stack check's limit (§2), and has a guard page. A firmware call that does
host work asks the trampoline to run it (`Request::Call`) and is resumed
straight after.

Freeing a thread discards its stack without unwinding it, as deleting a thread
does on real hardware. `errno` belongs to the host thread, so the CPU saves and
restores it around every switch: each RTOS thread keeps its own, as it would
with per-thread storage on a target. That also means firmware needs no unwind tables. Zephyr
builds don't emit them, and Boost's higher-level `fiber` (which unwinds on
destruction) aborted on them.

`FiberCpu` declares its `Image` before its threads, so the code outlives the
threads running it.

Within one instant, host events run first, then device models, then CPUs in
machine-id order, then outgoing frames are routed. A zero-latency delivery
therefore runs in another round at the same instant. Machines that run ahead
come after all of these.

## 9. Layout

```
include/costar.h, costar_host.h     the C ABI and the image↔engine table
include/costar_i2c.h, costar_spi.h  I2C and SPI transfers as channel frames
ports/common/                       image_stub.c, image_libc.c (in every image); image.map,
                                    image.exports, image.def (what an image exports, for each
                                    linker); busy_poll.c (INSTRUMENT, YIELD_ON_VOLATILE: CPU time)
ports/common/yield_plugin/          gcc.cc, llvm.cpp: YIELD_ON_VOLATILE's compiler plugins
ports/freertos/                     port.c, portmacro.h
ports/threadx/                      tx_port.h, tx_costar.c
ports/bare/                         costar_bare.h, bare.c: startup code without an RTOS
ports/zephyr/                       runner.c (native_sim runner on costar)
ports/zephyr/module/                Zephyr drivers for costar devices, the costar shield,
                                    costar_thread.c (threads' stack sizes for the runner), and
                                    the native_sim/native/64/costar board (twister)
src/costar/                         the engine (namespace costar)
  world.*     clock, machines, wires, plants, event loop
  next_events.hpp, lookahead.*  which machine is next; how soon one can reach another
  machine.*   Cpu + Devices; the firmware and host views of devices
  cpu.hpp     what runs firmware: the interface of every kind (§1)
  fiber_cpu.* images built for the host: threads, IRQ lines, timers, interrupt delivery
  irq.hpp     sets of IRQ lines, and their timers
  image_symbols.*, image_symbols_<os>.cpp  the variables of a loaded image, by name; reading the
              system's format (ELF, Mach-O, PE) for them, with object_file.hpp
  devices.*   Channel, Registers, Memory
  wires.*     links and buses: latency, speed, shared medium, faults
  chance.hpp  what random faults draw from
  gpio_wires.*, can_bus.*, lin.*   pins that are connected, CAN buses, LIN buses
  usb_*.*     a USB cable's packets (usb_packets.hpp), and the host at its end (usb_host.*)
  radio.*     the air between radios: transmissions, collisions, loss
  models.*    device models: parts on a bus that answer (I2C registers and
              EEPROM, SPI NOR flash)
  part_*.*    parts described by a file (§7): part_file.* reads one, part_script.* has its
              expressions, part_model.* behaves as it says; bus_parts.hpp
  events.*    host actions at virtual times
  plant.hpp   the Plant interface
  host.*      host links (UDP, TCP, streams) for bridges and consoles
  host_os.hpp, host_<os>.cpp   sockets and streams on each system, and the pty and TAP links
  os.hpp, os_<os>.cpp          loading libraries, temporary files, finding a debugger, host stacks,
                               this program's file
  terminal.hpp, terminal_<os>.cpp   raw terminals and stop signals for `costar run`
  qemu/       machines that QEMU emulates (§17): spec.hpp (what a scenario says),
              guest_cpu.* (one as a Cpu), board.* (QEMU held to a time), process.*
              (the child process), protocol.h, and plugin/ (GPL, loaded by QEMU)
  scenario.*  TOML scenario → Scenario → World; csv.* recorded data
  session.*   an interactive simulation on its own thread (actor)
  session_engine.*, forked_engine*   what it drives: a world in this process, or in its own (§10)
  pcap.*      what wires carried, as a pcapng capture
  cli.*       the costar command, as a library function: arguments, then
              `run` and `test`; cli_run.* runs a scenario in this process
              (real time, consoles, signals, breaks, timeouts), cli_firmware.* has the
              tools for target binaries, cli_process_<os>.*
              runs `test`'s scenarios in processes of their own, cli_report.*
              writes what they leave (trace outputs, goldens, artifacts, JUnit)
  saved_state.*  a point of a run in a file: --save-state, --from-state
  fingerprint.*  what a run depends on, to tell whether a saved state is of it
  debug.*     costar_debug_worlds and breaks, for debuggers
  target/     binaries built for a microcontroller, on a simulated chip (§15)
    system.*, bus.*, elf.*, board.hpp, core.hpp, peripheral.hpp, catalog.cpp
    loops.*        going round loops that wait many times at once
    cores.cpp, sharing.hpp   several cores: whose turn it is, and which memory they share
    target_cpu.*   a System as a Cpu
    image_file.*   the files that a machine's memories hold at first: ELF, HEX, S-record, UF2, uImage, raw
    board_file.*   TOML board file → BoardSpec (§16)
    arm/      the Cortex-M cores, and the Stellaris UART
    riscv/    the RV32 core, its interrupt controllers, SiFive's peripherals
    nrf/      the nRF52 peripherals, on model.* (tasks, events, shortcuts); ppi.*
              joins them, radio.cpp is on the air (§18)
    rp2040/   the RP2040's peripherals, on model.* (aliases that set and clear bits, narrow
              writes), pio.cpp among them; rom.cpp and rom/ are its boot ROM (§20)
    stm32/    the STM32 peripherals, one file each, on model.* (registers, clock
              gate, warnings); rcc.* hands out clocks, resets and shared interrupts
    gdb.*, gdb_server.cpp, history.*, debug_target.hpp   GDB's protocol, over TCP, and going back in time
    coverage.*, line_table.*                coverage and traces of a binary
    calls.*, hooks.*, interrupt_names.*     functions' calls and their arguments; what happens at them
    profile.*, threads.*                    where the time goes; which thread of an RTOS runs
    svd.*, unmodelled.*, stub.*             registers that no model has
  world_debug.*   GDB on one machine of a world
  debug_types.*   the types of a firmware's variables, from its DWARF
src/costar_grpc/                    the gRPC service over sessions (optional)
proto/costar/v1/costar.proto        the remote API
python/                             the Python client (package costar) and pytest plugin; tests/
tools/gdb/costar.py                 GDB commands: costar machines, threads, bt (docs/DEBUGGING.md)
tools/boards/                       board files from a Zephyr devicetree; vendors' SVD files to name
                                    registers in traces and to check the models (§16)
boards/, boards/chips/              the boards costar ships, and their chips (§16)
parts/                              the parts costar ships, described by data (§7)
apps/costar/                        the costar executable, with the example thermal plant
apps/costar-grpc/                   the costar-grpc server
  image.*     load a private copy of a firmware image
  abi.*       the costar_host table → Machine/Cpu
  trace.*     records, formatting (text, JSON lines, Perfetto), filters
  diff.*      unified diffs of golden traces
  time.hpp    Time (ns), kNever
  uint128.hpp 128-bit integers, on 32-bit hosts too
cmake/CostarFirmware.cmake          costar_add_{freertos,threadx,bare,zephyr}_image()
cmake/CostarImage.cmake             what they share: options, sources, linking as an image
cmake/CostarThreadX.cmake           where ThreadX's source comes from
cmake/CostarYieldPlugin.cmake       builds YIELD_ON_VOLATILE's compiler plugin
cmake/CostarScenarios.cmake         costar_add_scenario_tests(): one ctest per scenario
cmake/zephyr_image/                 links a Zephyr build's image for the costar board
cmake/costarConfig.cmake.in         the installed package's find_package(costar) entry point
cmake/toolchains/linux-i686.cmake   a 32-bit build (§13)
examples/consumer/                  a project using an installed costar
docker/Dockerfile                   the image: costar, Zephyr, twister, GDB, gRPC, the Python
                                    client; its base stage is the dev container (.devcontainer/)
action.yml                          the GitHub Action: install a release, run scenarios
tools/release/                      package.sh (the tarball), install.sh (the action's install),
                                    check-version.sh (the release workflow; docs/RELEASING.md)
firmware/                           test firmware (plain RTOS apps, and bare metal)
tests/target/drivers/               runs Zephyr's driver tests and ST's examples on the boards
tests/target/radio/                 Zephyr's and RIOT's radio firmware between boards (§18)
tests/target/os/                    recipes of other operating systems for the boards (§19)
tests/target/mcuboot/               a recipe: MCUboot swaps an application, and swaps it back (§15)
tests/                              doctest tests; scenarios/ with golden traces
third_party/FreeRTOS-Kernel         submodule (pinned)
```


## 10. Remote API: one server, one session model

There is one remote API, gRPC ([`proto/costar/v1/costar.proto`](../proto/costar/v1/costar.proto)).
JSON-RPC is dropped.

**`Session`** (`src/costar/session.*`) is in the engine library and doesn't
depend on gRPC:
- It's an actor. Its own thread builds and owns the `World`, and every public
  method is a command that thread runs between 1 ms slices of simulation.
  Nothing else touches the world, so there are no locks around it, no world
  checkouts, and no generation or revision counters.
- `run(until, realtime)` returns at once and the session runs in the
  background, as fast as it can or in step with the wall clock (serving host
  bridges). `pause()` stops it. A world with nothing left to happen stops by
  itself, unless it's real-time.
- `run(..., stop_on)` also stops at the end of the step (the instant) that
  records a trace record matching one of `stop_on` (machine, label, value, device,
  register, bytes in a frame). It then
  takes one step at a time, which gives the same sequence of steps, so the
  trace and replay are unchanged. A client stops at a record, not after
  some wall-clock delay, so what it does next lands at a deterministic point.
  In real time, a matching record from a host bridge (a frame arriving
  between steps) stops it at once.
- `stopped()` is a future that is ready once the session isn't running,
  with the status then (`Run` with `wait` replies with it). Every stop
  answers it, even one that a command right after undoes (`Pause`, then
  `Run`, handled together).
- Running in slices gives exactly the trace of one uninterrupted `run_until`
  (tested).
- `run_to(machine, symbol, until)` stops where a target machine is about to
  execute a function, label or address (`at_symbol` in the status). Called
  again, it goes on to the next time. With `hits`, it goes on until the n-th time,
  and `symbol_hits` counts them.
- `read_variable(machine, name)` reads a variable of the firmware as it is
  now. Changing one is an input, so it is recorded and replayed. Both work for
  images built for the host too, where a static variable is found if its name
  is unique in the image, and only by name: its address differs from run to
  run. `find_variable()` follows an expression (`settings.offsets[1].x`,
  `current->mode`) with the types in the firmware's DWARF (versions 2 to 5).
- `read_registers()` has a target machine's CPU registers; changing one is an
  input too.
- `save_point()` remembers the exact point of the run, inputs waiting to happen
  included, and `restore_point()` goes back to it as often as wanted.
- With target machines, `stop_on` stops at the end of the quantum that has the
  record.
- `input(...)` takes effect at a given virtual time (or now) and is recorded,
  together with the point in the run it was submitted at: the number of world
  steps taken by then. A step handles one instant, and the sequence of steps
  doesn't depend on how a run is sliced. So history is deterministic:
  `seek(t)` rebuilds the world and replays the scenario plus recorded inputs
  up to `t`, backwards or forwards.
  - Each input is queued after exactly as many steps as before, so it lands
    in the same place among the world's own events as it did the first time,
    even among events at the same instant.
  - Inputs after `t` are dropped.
  - Where the world can be saved (§8), the session keeps **keyframes** as it
    runs, and a seek or clone replays from the last one before `t`. They are
    at least 10 ms of virtual time apart; past 64, every other one goes and the
    spacing doubles. Neighbours share the 4 KiB pieces that didn't change. The
    result is the same as a replay from the start.
  - A seek to the time of a symbol stop goes to just before that stop, whose hooks
    haven't been told. From the stop itself, or from a state that was saved there, it
    stays at the stop.
  - A seek that fails leaves the world and its history untouched.
- **Images built for the host can't be saved**: their threads' stacks and data are
  the process' memory, full of addresses. But a process can be split in two.
  `ForkServer` (`forked_engine.hpp`, Linux) gives such a session a process of its
  own, and keeps halves of it as keyframes: `fork()` copies nothing but page
  tables. To go back, the kept half is split again and one of these runs on. A
  clone is a split too.
  - `fork()` is only safe in a process with one thread, and a gRPC server has
    many. So `serve()` starts one process before it has any other thread, and each
    session's process is split from that one. The session's thread in the server
    sends it commands over a socket.
  - It is the same code, run from the same inputs, so no result depends on it
    (`tests/forked_engine_test.cpp` compares the two). A crash of the firmware ends
    only its session, with an error in the status. These processes end with the
    server, also if it is killed while firmware is in an endless loop.
  - Keyframes are 10 ms of *computing* apart, and past 16 every other one goes. So
    what is replayed to go back is bounded, and short sessions split nothing.
  - Sessions stay in the server's process if every machine can be saved, if QEMU
    or a host bridge is part of the world, on macOS and Windows, while a debugger
    is attached, and with `costar-grpc --in-process`. They go back by replaying
    from the start, as `Session` does in other programs.
- `close()` stops a session at once, even while others still hold it.
  `DestroySession` closes the session and cancels its `Watch` calls.
- Trace readers hold a `TraceCursor`. A seek invalidates cursors started
  before it, so a reader can never mix two histories.
- If the simulation throws (a plant, say), the session stops and reports the
  error in its status.

**`costar-grpc`** (`src/costar_grpc/server.*`, built with
`-DCOSTAR_BUILD_GRPC=ON`) is a registry of sessions plus message translation:

| RPCs | Purpose |
|---|---|
| `CreateSession`, `DestroySession`, `ListSessions` | session lifecycle |
| `CloneSession` | a new, paused session with the same history at the same time: a branch |
| `Run`, `Pause`, `Status` | running; `Run` can `wait` for the run to stop, `stop_on` trace records, and `run_to` a symbol |
| `Input`, `Seek` | changing the world and its history (inputs include power, the firmware's variables and registers, hooks, and returning from a call) |
| `SavePoint`, `RestorePoint` | exact points of the run to go back to |
| `ReadVariable`, `FindVariable`, `ReadRegisters`, `ReadCall` | a machine's firmware: variables, with their types, the CPU's registers, and the call it is about to make |
| `SaveState` | this point of the run in a file, which `CreateSession` can start from |
| `StartProfile`, `StopProfile` | where the time of target binaries goes, in files |
| `ReadTrace`, `CapturePackets` | the trace so far, in parts; the wires' frames as a pcapng file |
| `Inspect` | machines, CPU states, devices, registers, memory, threads and their stack use |
| `Watch` | the trace from an index, then live; ends with `ABORTED` after a seek |

Errors map to status codes: unknown session `NOT_FOUND`, bad input
`INVALID_ARGUMENT`, bad scenario or firmware `FAILED_PRECONDITION`.

Like the CLI, the server is a library function taking the program's plants.
It prints the address it listens on, with the port the system chose for port
0 (`--listen 127.0.0.1:0`). SIGINT and SIGTERM shut it down cleanly: calls
still running after a second are cancelled, then every session is closed,
so images are unloaded and coverage data written. `--until-stdin-ends` does the
same when standard input ends, for a program that starts a server and must not
leave it behind: it holds a pipe to it, which the system closes with it.

**The Python client** ([`python/`](../python), package `costar`) wraps the
API for scripts and tests:
- **Stubs are generated, not committed.** `setup.py` generates `costar.v1`
  from `proto/` with grpcio-tools when the package is built (an sdist
  carries a copy of the proto), and costar's CMake build generates them into
  its build directory for the tests. Generated code refuses a protobuf or
  grpcio runtime older than its generator (it checks at import), and
  protobuf asks that gencode not be checked in. Generating at build time
  keeps them in step with the proto, with nothing to go stale; the package
  then requires `protobuf` and `grpcio` at least as new as the versions its
  stubs were generated by, so pip installs runtimes that load them. The
  cost: building the package needs grpcio-tools, which pip installs by
  itself.
- `Server` runs `costar-grpc` on a free port and stops it with SIGTERM, or by
  `--until-stdin-ends` if the script is killed;
  `Client` connects to any server.
- `Session.wait_for(label, text, machine, value, timeout)` is `Run(wait,
  stop_on)` in a loop. The server stops at each record with the label,
  machine and value; the client checks the regular expression on the text,
  and runs on if it doesn't match. The timeout is virtual time. A search
  starts after the record the previous one returned (after a seek: at the
  seek's time), so records that already happened count.
- **The firmware itself:** `read("mcu", "settings.offsets[1].x")` and `set()` use the
  variable's type: numbers, enumerators' names, text, lists and dicts. A dict
  writes only the members it has. `run_to(machine, symbol, hits=)`,
  `count_calls()`, `run_until_return()` and `registers()` are for target binaries.
- **Hooks** (§15), for target binaries: `hook("mcu", call="k_malloc", returns=0,
  skip=2, times=1)` lets the third allocation fail. `hook()` also takes `at`,
  `watch`, `interrupt` and `access`; its result has `wait()`, `records()` and
  `remove()`, and `then=` is a function to call with each record, once the server has
  stopped there. The server names a hook that has no name, `hook 3 of mcu`, after
  the number of the session's inputs, so that names stay apart in clones and after
  `state=`. A test that must decide during the call runs to it:
  `run_to("mcu", "i2c_transfer")`, then `call("mcu")` for the arguments, and
  `return_from_call("mcu", -5)`, or it goes on.
- `save_state(file)` and `create_session(..., state=file)` are `--save-state` and
  `--from-state` (§7), and `start_profile(*files)` and `stop_profile()` are
  `--profile`.
- **Consoles:** `console("mcu.uart0", prompt="> ")` has `wait_line(regex)`,
  `wait_text()`, `wait_prompt()`, `write_line()`, `command(line)`, which returns what
  the shell printed, and `expect_nothing(duration)`. Characters are typed one by one,
  at 115200 baud unless told otherwise: firmware whose UART has a small FIFO loses
  what comes too fast, as on a board.
- **Pins:** `pin(device, n)` and `led(device, n, active_low=)` have `wait()`,
  `wait_edge()`, `expect_pulse()`, `expect_blinking(period=, duty=, tolerance=)`,
  `expect_steady()`, `measure()` for a `Waveform`, and `drive()`, `release()` and
  `pulse()` for a button. `pwm(device, channel)` has the period and duty cycle that
  the firmware set. All of it comes from the trace, so it is exact.
  `wait_input_edge()` is for what a `[[gpio]]` wire, a part or the test does to a pin.
- **Buses:** `i2c()` and `spi()` watch a controller: `wait()` for a transaction, or
  `expect()` a sequence of them. `can()` sends and receives frames from a passive
  machine; of any controller on a `[[can]]` bus, `wait_state("bus-off")` and `errors()`
  tell how it fares. `deliver()` and `send()` take what is wrong with a UART's bytes
  (`line="framing"`). `costar.isotp` is ISO 15765-2 (block sizes, separation times, CAN FD,
  extended addressing) and `costar.uds` a client for ISO 14229 services.
- **USB:** `usb("pc")` is the host of a `[[usb]]` (`costar.usb`): `wait_configured()`,
  `plug()`, `suspend()`, `console()` for the serial port, `wait_report()`,
  `read_blocks()` and `write_blocks()`, `control()`, `read()` and `write()` for transfers
  of the test's own, and `wait_transfer()` for anybody's.
- **Parts in Python** (`costar.parts`): `attach("board.i2c", I2cBus({0x48:
  RegisterPart(...)}))`, `SpiBus`, `IsoTpPart` for an ECU, or a `PythonPart` that sees
  the frames. The session stops when a frame arrives, and the part's answer is an
  input at that instant, so it is replayed without the part. `at(time, function)`
  calls a test's own function on the way.
- `save()` and `restore()` bring everything back that a test has: the world, Python
  parts, and what consoles and buses have read. `clone()` takes them along.
- `play(csv, columns)` plays recorded data in, as a scenario's `csv` does.
  `write_trace()` and `write_pcap()` write files.
- What fails says what was waited for, what came instead, and the last trace
  records before it.
- **Plants in Python, in lockstep.** `Session.lockstep(period, until, step)`
  runs to just before each step's time t (t − 1 ns), calls `step` with a
  snapshot of the devices, and queues its inputs at t. At t, host events
  come before the CPUs, so the firmware sees exactly what a compiled plant
  stepped at t would have shown it; the thermostat test gets the compiled
  plant's golden trace. The inputs are recorded like any others, so `seek`
  and `clone` replay them. This scripts the physical world without
  embedding Python in the engine; the price is a few round trips per step.
- The pytest plugin (a `pytest11` entry point) has the fixtures
  `costar_server` (a `Client`, one server per test run), `costar_images` and
  `costar_session` (a factory; sessions are destroyed after the test), and
  the options `--costar-grpc`, `--costar-address`, `--costar-images` and
  `--costar-artifacts`. A failing test's report ends with its sessions' last trace
  records, and `--costar-artifacts DIR` keeps their traces and packets.
- Boards and parts that costar ships are found by a server of your own too: the
  client looks in `$COSTAR_DATA`, beside a `costar` or `costar-grpc` on the `PATH`,
  and in the source tree it is in, and adds what it finds to the image
  directories.
  `python/tests` drives costar's test firmware with it, under ctest.

## 11. Why costar was restarted

In costar_legacy:
- FreeRTOS `tasks.c` and `timers.c` were string-patched at build time, and Rust
  picked which task ran by writing `pxCurrentTCB`. `vTaskSwitchContext` was
  never called.
- Firmware had to call `sim_create_task` and `sim_bridge_register`.
- Zephyr was rebuilt with the `cc` crate from a hand-picked file list plus ~80
  vendored generated headers.
- IRQ "delivery" only wrote trace events; no ISR ever ran.
- Five thread-local activation stacks tracked the "current machine".
- There were about six run loops and two RPC servers.

## 12. Build order

1. ✅ **FreeRTOS on the virtual CPU.**
   - Port, CPU, images, World.
   - Unmodified ping-pong app, two independent copies of one image, tickless
     and non-tickless idle, deterministic reruns, repeated mid-run teardown.
2. ✅ **Zephyr on the virtual CPU.**
   - native_sim runner; unmodified Zephyr app matches stock native_sim's
     output.
   - Two independent copies, mixed Zephyr + FreeRTOS worlds, mid-run teardown.
3. ✅ **Devices, wires, plants.** Interrupt-driven FreeRTOS drivers (ISR →
   `vTaskNotifyGiveFromISR`), links and buses with timing and faults, a
   plant closing a control loop through registers, memory logging.
4. ✅ **Scenarios and CLI.** TOML scenarios, `costar run` / `costar test`
   with golden traces, and legacy's scenarios ported.
5. ✅ **Sessions and gRPC.** Actor sessions with deterministic seek, the
   `costar.v1` API, and an end-to-end test whose streamed trace equals the
   scenario's golden file.
6. ✅ **Zephyr drivers** for costar devices: an out-of-tree module (UART,
   flash) and the `costar` shield. The test app uses Zephyr's UART interrupts
   and flash APIs on costar devices.
   - Still to do, in the microcar repository: the **microcar migration**.
     Firmware calls `costar.h` devices instead of `sim_*`, the Rust plant is
     ported to a C++ `Plant`, and scenarios become TOML.
7. ✅ **Host bridges.** UDP, TCP (listen or connect) and TAP links, real-time
   runs and sessions. Tested with real sockets against interrupt-driven
   firmware.
8. ✅ **costar_legacy's remaining features** (§14): scenario expectations,
   machine power cycling, delay and frame-matched faults, busy-loop
   preemption, ztest, and session clones. Regression probes for the bugs that
   legacy's last PRs found.

## 13. Build and dependencies

- C++20, C11, CMake ≥ 3.28. Ninja and ccache are recommended.
- **Optimization.** Unless the project says otherwise, the engine gets `-O3`,
  and costar's other targets and every image that `costar_add_*_image()`
  builds get `-O2` (`costar_optimize_by_default()`). `CMAKE_BUILD_TYPE`, or
  a `-O` option in the compiler flags or in `add_compile_options()`, wins,
  whether costar is the project or part of one. `assert()` stays on without
  a build type. Sanitizer and coverage builds aren't optimized by default.
  Zephyr optimizes the code it builds as its Kconfig says.
- **Boost.Context**:
  - Found via `find_package(Boost CONFIG COMPONENTS context)`.
  - Otherwise fetched: Boost 1.90 CMake tarball, about 100 MB once, building
    only Boost.Context.
- **doctest** (tests) and **toml++** (scenarios, header-only, private to
  the files that read scenarios, boards and parts) are fetched.
- **gRPC and protobuf** (optional, `-DCOSTAR_BUILD_GRPC=ON`) come from the
  system. CI uses Ubuntu's packages. Only `costar_grpc` includes their headers,
  so engine edits don't recompile them.
- **The Python client's tests** (with gRPC) need a Python with `grpcio`,
  `grpcio-tools` and `pytest`: `COSTAR_PYTHON`, or else the Python CMake
  finds. Without one they are left out. The Python gRPC library talks to
  older C++ servers (tested against gRPC 1.51).
- **ThreadX images** need ThreadX's source: `COSTAR_THREADX_DIR`, or a release
  that is fetched (about 11 MB), v6.5.2.202603b.
- **`YIELD_ON_VOLATILE`** (optional) needs a C++ compiler and the headers for
  the C compiler's plugins: `gcc-<version>-plugin-dev` or `llvm-<version>-dev`
  on Debian and Ubuntu, `gcc-plugin-devel` or `llvm-devel` on Fedora.
  `COSTAR_YIELD_PLUGIN_INCLUDES` adds places to look for them. The compiler
  loads the plugin; nothing of it goes into costar or an image. Without the
  headers, its tests are skipped. Apple's Clang loads no plugins that costar
  could build, so there it isn't available.
- **Zephyr images** (optional) need:
  - a Zephyr tree (`COSTAR_ZEPHYR_BASE`, defaulting to `$ZEPHYR_BASE`; tested
    with v4.5.0);
  - a Python with `scripts/requirements-base.txt` (`COSTAR_ZEPHYR_PYTHON`);
  - Ninja, or GNU Make as a fallback.

  No Zephyr SDK is needed: native_sim uses the host compiler. Without a Zephyr
  tree, Zephyr images and tests are skipped.

- **Board checks** (optional, §16, §18), each left out without what it needs:
  - `COSTAR_SVD_DIR`: ST's and Nordic's SVD files, to compare register names, offsets and
    reset values with the models.
  - `COSTAR_ZEPHYR_BASE` (and `COSTAR_HAL_STM32`, if Zephyr's `hal_stm32` module
    is elsewhere) also compares the shipped boards with Zephyr's
    devicetrees. Without that module only Nordic's boards can be compared, and the
    test counts as skipped.
  - `COSTAR_STM32_DRIVER_TESTS=ON` runs Zephyr's driver tests, and with
    `COSTAR_CUBE_F4`, `_F1`, `_F7`, `_G0`, `_H7` or `_L4` (a clone of STM32CubeF4 and so on, with its
    submodules) ST's examples.
    They need `arm-none-eabi-gcc`, and about half an hour.

- **Sanitizers and coverage** (`COSTAR_SANITIZE=address,undefined`,
  `COSTAR_COVERAGE=ON`) apply to costar's targets, to every image built by
  `costar_add_*_image()` (for Zephyr, costar's runner but not Zephyr's own
  build), and to targets passed to `costar_instrument()`:
  - **Fiber switches.** `FiberCpu` tells ASan about every switch between the host
    stack and a thread's stack (`__sanitizer_start/finish_switch_fiber`).
    Before discarding a thread that has run (freeing it, powering off), it
    switches into the thread once more, and the thread switches straight
    back as finished, so ASan frees its fake stack. It also unpoisons a freed
    thread stack, so a later mapping at the same address starts clean.
  - **Heap.** FreeRTOS images default to `heap_costar`
    ([`ports/freertos/heap_costar.c`](../ports/freertos/heap_costar.c)), a host
    `malloc()` per block, since ASan can't see inside `heap_4`'s static array.
    Each block's header is poisoned, so underruns are caught too. It has
    `heap_4`'s API and its `configTOTAL_HEAP_SIZE` limit (counting the bytes
    asked for). It frees what is left when the image is unloaded: a
    machine's RAM going with it isn't a leak.
  - **Symbols.** In ASan builds, an image's private copy
    (`/tmp/costar-<image>-XXXXXX.so`) stays on disk until the image is
    unloaded, so reports have symbols. A run that dies (an ASan report, a
    timeout) leaves its copies behind.
  - **`costar test`.** A finding ends its scenario's process, so it fails
    that scenario, with the sanitizer's report on standard error.
  - **Fatal findings.** UBSan findings are fatal (`-fno-sanitize-recover`).
  - **Coverage.** Every copy of an image writes to the same `.gcda` files,
    which gcov merges.

- **Debugging.** `src/costar/debug.cpp` and `fiber_cpu.cpp` are always compiled
  with `-g`, so `tools/gdb/costar.py` can read Worlds, Machines, CPUs and
  threads in any build; that adds debug information, not code. Under a
  debugger, image copies stay on disk until unloaded, so GDB can reread
  their symbols ([DEBUGGING.md](DEBUGGING.md)).
- **32-bit builds** (`-DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/linux-i686.cmake`,
  needs `gcc-multilib g++-multilib`) compile everything with `-m32`: the
  engine, the `costar` command, the tests and the images. Firmware then has
  an MCU's ILP32 data model (4-byte pointers, `long` and `size_t`) instead of
  the host's LP64 one, so bugs that depend on those sizes show up. An image
  is `dlopen`ed into the engine, so both must be 32-bit; Zephyr images use
  board `native_sim` (§5). Notes:
  - x86's ABI aligns 8-byte members to 4 inside structs, where ARM's AAPCS
    aligns them to 8, so struct layouts with `uint64_t` or `double` members
    still differ from Cortex-M's. Plain `char` is also signed on x86 and
    unsigned on ARM.
  - The FreeRTOS port's types follow the data model: `StackType_t` is
    `uintptr_t`, `BaseType_t` is `long`, so both are 4 bytes, as on
    Cortex-M.
  - The engine works at either word size. Wire timing no longer uses
    `__int128`, which 32-bit x86 lacks, and a memory device's `size` is
    limited to what a `size_t` holds (4 GiB − 1 byte, rather than 4 GiB).
  - Ubuntu has no 32-bit Boost or gRPC packages, so Boost.Context is
    fetched and built 32-bit, there are no install rules, and CI builds no
    `costar-grpc` (so no Python client tests either).
  - The GDB extension reads x86_64 contexts, and twister's board is
    `native_sim/native/64/costar`, so a 32-bit build doesn't register the
    GDB or twister tests.
  - AddressSanitizer and UBSan work on i686: CI's `build-32bit` job doesn't
    run them, but the suite passes under them.
  - `tests/scenarios/data_model/` has an image of each RTOS report its
    sizes and a struct's layout. A 32-bit build registers the ILP32
    scenarios and a 64-bit one the LP64 ones, so CI shows which model the
    images really have.

- **Host systems.** What differs between systems is in the engine's
  `*_linux.cpp`, `*_macos.cpp`, `*_posix.cpp` (both) and `*_windows.cpp`
  files, which CMake chooses from. Images are named `<name>.so` on every
  host, so scenarios need no change, and golden traces are the same.

  | | Linux | macOS | Windows |
  |---|---|---|---|
  | Processors | x86_64, i686, arm64 | arm64, x86_64 | x86_64 |
  | Compilers | GCC, Clang | Apple's Clang | MinGW-w64 (Clang), with the same C runtime (UCRT) for costar and its images |
  | FreeRTOS, ThreadX and bare-metal images | yes | yes | yes |
  | Zephyr images | yes | no: native_sim needs Linux | no |
  | Target binaries on boards (§15, §16), and their GDB server | yes | yes | yes |
  | Machines that QEMU emulates (§17) | x86_64, arm64 | no: an error says so | no: an error says so |
  | Variables of host images by name | yes | yes | with the COFF symbol table that MinGW-w64 writes (not with `-s` or a PDB) |
  | Going back in a session with host images (§10) | from keyframes (`fork()`) | by replaying | by replaying |
  | `INSTRUMENT` | yes | yes | yes |
  | `YIELD_ON_VOLATILE` | yes | with LLVM's Clang, not Apple's | no |
  | UDP and TCP bridges, `--console` | yes | yes | yes |
  | pty bridges | yes | yes | no: an error says to use raw TCP |
  | TAP bridges | yes | no | no |
  | `tools/gdb/costar.py` | x86_64 | no | no |

  **The same results on every host.** Traces, goldens and hashes don't depend on
  the system or the processor costar runs on, nor do saved states between 64-bit ones:
  - The engine's and the images' code is compiled with `-ffp-contract=off`
    (`costar_same_arithmetic_everywhere()`): compilers for arm64 otherwise fuse a
    multiplication with the addition behind it, which rounds differently.
  - Times in scenarios become nanoseconds with integers. A `long double` has 64
    bits of precision on x86_64, 113 on arm64 Linux and 53 on Apple's arm64.
  - The cores do multiply-add with integers on Windows, as MinGW-w64's `fma()`
    is often wrong by a last place (`target/host_fma.hpp`).
  - Generated numbers come from code of costar's own, not from the C++
    library's distributions, and nothing is printed in a hash table's order.
  - Files that are compared are read and written as bytes, and git keeps them
    with `\n` on Windows (`.gitattributes`).

  What still differs is in the firmware of images built for the host: the sizes
  of its types (`long` has 4 bytes on Windows, and plain `char` is unsigned on
  arm64 Linux), the last digits of the host's `sin()`, `exp()` and the like, and
  how many basic blocks `INSTRUMENT` counts, which is up to the compiler.
  Target binaries have none of these.

  How far each is tested. **Nothing has run on a Mac, on Windows or on an arm64
  processor yet**: CI's jobs for them will be the first to.
  - Linux on x86_64: everything, in CI and by hand.
  - Linux on arm64: a cross build (GCC 15) passes the test suite under qemu-user,
    the target cores' and boards' tests included. The registers, memory and traces
    of the test binaries, and the traces of scenarios, are byte for byte those of
    x86_64. qemu-user can't run the test of `--console` on a terminal (it lacks
    `TIOCGDEV`), `cli_isolation`'s step under GDB, or the tests of sessions in
    processes of their own (it has threads itself). QEMU guests weren't tried
    there: their plugin compiles and links.
  - Windows: a zig (Clang, MinGW-w64) cross build passes the tests under Wine,
    with the same golden traces and the same registers, memory and traces.
    Variables of host images were tested with images from MinGW-w64's GCC, as zig
    writes no COFF symbol table. Typing at a `--console` hasn't been tried, nor
    has piping text to one, which Wine can't do.
  - macOS: everything compiles and links for both processors with zig, and compiles
    with the headers of LLVM 19's C++ library, about as old as Xcode 16's. The
    reader of variables found those in images for both processors, on Linux.
  - Linux on i686: CI's `build-32bit` job. By hand, only that the RISC-V core
    compiles.

  Notes on Windows:
  - `--console` reads a console, a file or a Windows pipe. A pipe that can't
    be looked into without reading it, such as a Unix pipe under Wine, is an
    error.
  - A write to a console or a pipe can block there, and costar can't tell
    beforehand. If nobody reads its output, a real-time run ends at the second
    Ctrl-C, not the first.
  - Windows can't delete a loaded DLL, so an image's private copy is deleted
    when the image is unloaded. A run that is killed leaves its copies in the
    temporary directory, and so does a scenario that crashes.
- **Installing** (`cmake --install`) gives a CMake package, used with
  `find_package(costar 0.2)`:
  - targets: `costar::costar`, `costar::costar-cli`;
  - with `COMPONENTS grpc`, if built with gRPC: `costar::costar_grpc` and
    `costar::costar-grpc`. They are in their own export set
    (`costarGrpcTargets.cmake`), and gRPC is looked for only when the
    component is asked for, so the rest needs only Boost.Context. As an
    `OPTIONAL_COMPONENTS`, it is looked for quietly, and costar is found
    without it (`costar_grpc_FOUND` false);
  - the image and scenario functions;
  - the ports, `costar.h` and the FreeRTOS and ThreadX sources that images
    build from (ThreadX's only if costar's own tests are built), in `share/costar` in the same layout as this tree;
  - the GDB extension, `share/costar/gdb/costar.py`.

  It needs Boost.Context from the system: a fetched Boost can't be exported
  with costar, so then there are no install rules (`COSTAR_INSTALL`).
  The package's version check is `SameMinorVersion`: while costar is 0.x, a
  minor release can change the host ABI and the CMake functions, so
  `find_package(costar 0.2)` doesn't accept 0.3.
  `tests/install_consumer.cmake` installs costar, builds
  [`examples/consumer`](../examples/consumer) against it, and checks the
  grpc component (found with gRPC, an error without; optional, found or
  not, with costar found either way, gRPC missing included).
- **Releases** (`.github/workflows/release.yml`, on a `v<version>` tag;
  [RELEASING.md](RELEASING.md)). The tag must match `project(costar
  VERSION)` and the Python package's version, optionally with a
  pre-release suffix (`v0.3.0-rc.1`; `tools/release/check-version.sh`).
  A pre-release's GitHub release is marked as one, its tarball and wheel
  are named for it, and its image gets only its own tag. A release is built and tested in
  Release, with Zephyr, gRPC, the Python client and twister, and publishes:
  - **a tarball** for x86_64 and one for arm64,
    `costar-<version>-ubuntu-24.04-<uname -m>.tar.gz`
    (`tools/release/package.sh`): `cmake --install` of that build, with
    gRPC. It isn't stripped, so the GDB extension can read `debug.cpp`'s
    and `fiber_cpu.cpp`'s types. The binaries need Ubuntu 24.04's glibc and
    Boost.Context 1.83 (`libboost-context-dev`);
  - **the image**, `ghcr.io/zacharyvmm/costar:<version>`, `:<major.minor>`
    and `:latest`, from [`docker/Dockerfile`](../docker/Dockerfile): Ubuntu
    24.04, Zephyr v4.5.0 and one venv (on the `PATH`) with Zephyr's and
    twister's requirements and pytest. Its build builds costar with gRPC,
    runs all of its tests, then installs it in `/usr/local` and the Python
    client in the venv. Its `base` stage, everything but costar, is the
    dev container (`.devcontainer/devcontainer.json`);
  - **the Python client's** sdist and wheel.
- **The GitHub Action** ([`action.yml`](../action.yml), composite) runs
  `tools/release/install.sh`: Boost.Context from apt if it's missing, the
  release tarball (by default the version in the action's own
  `CMakeLists.txt`, so `zacharyvmm/costar@v0.2.0` installs 0.2.0) extracted
  into `$RUNNER_TEMP/costar`, its `bin` on the `PATH` and the prefix on
  `CMAKE_PREFIX_PATH`. With `scenarios`, it runs `costar test --junit
  --artifacts`, and uploads both when that fails. CI's `action` job uses
  it from the checkout (`uses: ./`) with the tarball the main job made, on
  a runner without gRPC, to build `examples/consumer` and run and fail a
  scenario.

Measured on this machine (8 cores, GNU Make):

| Build | Time |
|---|---|
| Clean build, including Boost.Context and two firmware images | 4.4 s |
| Rebuild after editing an engine file | ~0.9 s |
| Rebuild after editing `port.c` | 0.1 s |

## 14. costar_legacy's features, and where they are now

| costar_legacy | costar |
|---|---|
| FreeRTOS tasks, queues, delays, timers, semaphores, event groups, notifications, deletion, static tasks | The unmodified kernel, all of it. `firmware/freertos_kernel_probe` checks what legacy got wrong. |
| Zephyr threads, `k_sem`, `k_mutex`, `k_msgq`, `k_work`, `k_timer`, ztest | Unmodified native_sim builds, ztest included (`tests/scenarios/zephyr/ztest.toml`). |
| UART, GPIO, timer, I2C, SPI, CAN, ADC, temperature sensor, EEPROM, flash, IRQ controller | Three device shapes: channels (UART, CAN, SPI, I2C, Ethernet, BLE HCI), registers (GPIO, ADC, sensors) and memory (EEPROM, flash, block devices), plus watchdogs (§6). Timers and IRQ lines belong to the CPU. Zephyr drivers: UART, flash, entropy, GPIO, CAN, watchdog, I2C, SPI, ADC, PWM, EEPROM; a temperature sensor is an ADC channel (or a register) fed by a plant. I2C and SPI parts (register-mapped sensors, 24xx EEPROMs, SPI NOR flash) are device models, so Zephyr's own sensor, EEPROM and flash drivers run. |
| Fault injector: I2C NACK, SPI and CAN corruption, UART framing errors, GPIO stuck-at | Wire faults (drop, corrupt, delay), by time window and frame prefix. I2C models' `nack` faults. Stuck inputs are register inputs or plants. |
| Scenario faults: `reboot` with downtime, `drop_frame` / `delay_frame` by CAN ID | `power` inputs; wire faults with `match`. |
| Scenario faults: `force_temperature`, `stop_heartbeat` | Plant parameters and register inputs: they were microcar's, not costar's. |
| Injections: `ble_event`, `block_data`, `bus_inject` | `deliver`, `write` and `send` inputs. |
| `[[expect.event]]`, `[[expect.no]]`, golden traces | The same, matched on trace labels (§7). |
| Instrumentation tiers 1–3 | `INSTRUMENT`, `INSTRUMENT_KERNEL` or `YIELD_ON_VOLATILE` (§5), at a per-machine speed (§2), plus `costar_cpu_poll()`. |
| Multi-machine World, links, CAN bus, plants, per-machine RTOS | World, wires (`shared_medium` for buses), plants, an image per machine. |
| TCP bridge, TAP bridge, host I/O | Host bridges: UDP, TCP (length-prefixed or raw), pty, TAP (§6); `costar run --console` (§7). |
| TAP networking through smoltcp | Zephyr's own network stack on `costar,eth` (§5), between machines or over a TAP bridge. |
| JSON-RPC and gRPC servers, keyframes, reset, clone | One gRPC API. `Seek`, from keyframes where a session can keep them (§10), or by replaying; reset is a seek to 0. `CloneSession`. |
| GUI display frames and touch events | Memory and channel devices, seen through `Inspect` and `Watch`. There's no framebuffer-specific RPC yet. |

Not ported:
- **FreeRTOS+TCP.** FreeRTOS firmware can exchange Ethernet frames over
  channels, wires and TAP bridges, but costar has no `NetworkInterface` for
  FreeRTOS+TCP yet. (Zephyr firmware has its own stack on `costar,eth`, which
  replaces legacy's smoltcp bridge.)
- **A deterministic entropy device for FreeRTOS.** Zephyr has
  `costar,entropy`; FreeRTOS firmware can seed its own generator from a
  register.
- **CLI extras:** `costar shell` and `replay` (sessions and `Seek` cover
  them), the JSON-RPC server and its Go client (dropped for gRPC). JSONL
  output and machine filters are back as `--format jsonl` and `--machine`
  (§7), and `--watchdog` is now stall detection and `--timeout-s` (§2).
  Firmware watchdogs are devices (§6).
- **Zephyr on Windows and macOS.** Its native_sim board needs Linux (§13).

## 15. Target binaries

`src/costar/target/` runs the ELF file made for the real chip. A `BoardSpec`
says which core, memories and peripherals there are; `System` builds them and
owns the clock. One instruction takes one cycle, and a peripheral's deadline
falls between two instructions, so the result is the same whatever slices the
system is run in. Models reach the rest of the chip through `Chip` only. What
firmware uses and a model doesn't have stops it with a message.

### Images

What is in a machine's memories when the power comes on is one file (`image`) or
several (`images`). `image_file.*` tells the format from the contents:

- **ELF** for Arm or RISC-V, loaded at its physical addresses. Some flattened
  Arm images, including Hubris, are marked `ET_REL` even after linking. They
  can run if the load segments give fixed addresses, the sections agree, the
  entry address points to Thumb code in the image and there are no symbols or
  relocations. Ordinary object files still need a linker.
- **Intel HEX** and **S-records**, with their checksums, record counts and end record.
- **UF2.** Blocks that aren't for the main flash are left out, but count when the
  file says how many it has. If the file is for
  several families of chips, `family = 0xe48bff56` says which.
- **uImage**, as `mkimage -C none` makes it, at its load address: as U-Boot's
  `bootm` would have left it. Compressed images and those of several files are
  errors. For a U-Boot that runs on the machine itself, give the file as a raw
  binary where U-Boot looks for it.
- **A raw binary** needs an `address`, and `format = "binary"` if it could be
  taken for one of the others.

An Arm ELF can declare its architecture profile in the file attributes.
Cortex-M boards reject images marked for Cortex-A or Cortex-R before reset.
If the profile is missing or ambiguous, the loader still accepts the file.
It does not try to infer the profile from the entry address.

The core starts as the chip does. A Cortex-M reads its vector table where its
reset does, and no file's entry point matters. A RISC-V core starts at the entry
of the first file that has one. Set `entry` in `[[machine]]` to give a RISC-V
machine a different reset PC, for instance when starting where a bootloader would
have jumped. This changes neither the load addresses nor the symbols.

If the vector table is blank, the machine stops
and says so: then the bootloader is missing, or the application was linked to run
behind one.

Files may not overlap, and all they hold must be in a memory of the board. The
messages name both files, or the memories.

Symbols come from every image that is an ELF. If it was stripped and has a
`.gnu_debuglink`, they come from the file which that names, next to it or in
`.debug/`, if its checksum is right. `symbols` lists ELF files that are there for
their symbols and debug information only. The images must put all of their
functions where they belong, or symbols of another build, or of a file that is cut
short, would mislead: `check = false` allows it, for an update that isn't at its
address yet. Where several files have a symbol of the same name, `app:main` says
which. The part before the colon is `name`, or the file's name without `.elf`.
Variables, `stop_at`, coverage and traces work with all of them; `costar run
--gdb` prints a GDB command that loads them.

[`tests/target/mcuboot/run_mcuboot.py`](../tests/target/mcuboot/run_mcuboot.py)
builds MCUboot and signed applications for the nRF52840 DK, unmodified, and runs an
update that is swapped in and, because it doesn't confirm itself, swapped back out;
and one that confirms itself and stays. It isn't in ctest, since it needs Zephyr's
modules and a compiler.

### The RISC-V core

`target/riscv/` is an RV32 core for microcontrollers: I or E, M, A, F, D, C,
Zicsr, Zifencei, Zicntr, Zba, Zbb, Zbc, Zbs, Zcb, machine and user mode, and
PMP. The core type's name in the board says which of them it has
(`rv32imac`), or its `isa` parameter does; `hart.hpp` lists the others.
There is no supervisor mode, no vector unit and no debug triggers: `tselect`
reads as a core without any.

On `rv32`, append `_xvexriscv` or `_xandes` to the board's `isa` to select
vendor registers. VexRiscv has an array of 32 interrupt lines, a mask at
0xBC0 and the masked pending bits at 0xFC0. Andes V5 has `mcache_ctl`,
`mmisc_ctl` and `mxstatus`, including the switch for misaligned accesses.
Other cores still trap on these register numbers.
For older cores without supervisor mode, `legacy_delegation = true` in
`[core]` makes `medeleg` and `mideleg` read as zero and ignore writes as
in privileged ISA 1.9.1. Both registers are absent by default.

```
bytes ─decode.hpp→ Insn ─code_cache→ CodePage ─Hart::interpret()→ ops.hpp on HartState
```

- `decode.hpp` turns an instruction into a plain struct and executes nothing.
  `ops.hpp` is the meaning of each one, inline functions over a plain state
  struct, which generated code could call as well.
- Code is decoded a page at a time. A page is decoded again when its memory
  changes: by the firmware's own stores, by DMA, or by a debugger. A store to
  code that was already decoded is seen at once, not only after `fence.i`.
- Loads and stores to RAM go through a small table of pages that the PMP and
  the bus allow, without a call.
- Floating point is `softfloat.hpp`, on integers. The host's FPU only helps
  where its result is sure to be the same, flags included.
- An instruction that traps takes a cycle but doesn't count in `minstret`.
  Taking an interrupt takes none.
- A trap handler can itself fault. A repeated fault at its entry stops the
  machine immediately. For faults further inside, the core checks every 256
  consecutive exceptions at the same instruction for a direct path from the
  handler entry or a steadily descending stack. Returning with `mret` or taking
  an interrupt clears that history. The diagnostic includes the earlier fault
  when available.
- Semihosting works in the usual way (`slli`, `ebreak`, `srai`): console,
  time, exit and command line.

Every interrupt goes through `Chip::set_irq` (`interrupts.hpp`). A board's
source goes to the peripheral named `plic` or `clic`. Without either, it goes
to the core's own Hazard3 controller (parameter `xh3irq`), or else to `mip`
from bit 16. The PLIC and the CLINT drive bits of `mip` by lines above 1024.

On the FE310, SiFive SPI accepts byte writes to `txdata`. The PWM supports
sticky and deglitched interrupts. Reported pulses describe the comparators
before the interrupt bits are held.

| Peripheral type | |
|---|---|
| `riscv-clint`, `riscv-plic` | As in QEMU's `virt` and SiFive's chips. |
| `andes-nceplic100`, `andes-plic-sw`, `andes-plmt100` | Andes external interrupts, software interrupts and machine timer. |
| `andes-atcpit100`, `andes-atcwdt200`, `andes-atcgpio100`, `egis-et171-aosmu` | Interval timer, watchdog, GPIO and the ET171 system controller. |
| `riscv-clic` | Draft 0.9, machine mode: levels, selective hardware vectoring, `mnxti`, `mscratchcsw`, registers in memory or by `miselect`. |
| `ns16550`, `sifive-uart` | A costar channel each, with the bit times that their divisors set. |
| `litex-uart`, `litex-timer` | A UART channel and a countdown timer. Set `events` to match the gateware, and the timer's `csr_data_width` to 8 or 32. |
| `sifive-prci`, `-gpio`, `-aon`, `-pwm`, `sifive-test` | The FE310's clocks, pins, watchdog, RTC and PWM; QEMU's exit device. |
| `sifive-spi`, `opencores-i2c` | A costar channel each, with the requests of `costar_spi.h` and `costar_i2c.h`. The SPI flash that the FE310 runs from is memory, not a part on its bus. |
| `miv-coreuart` | CoreUARTapb, polled, without FIFOs. A channel with timing from the programmed divisor and frame format. |
| `miv-coretimer` | CoreTimer, a prescaled 32-bit down counter with one-shot and periodic operation and one interrupt. |
| `coregpio` | CoreGPIO on a 32-bit bus. Set `pins` (default 32) and the `pulled_up` mask. Connect one interrupt per port or per pin. Register 0 drives the inputs, 1 reads the outputs and 32 + n drives pin n. |

[`qemu_virt_riscv32`](../boards/qemu_virt_riscv32.toml) is QEMU's `virt`
without flash, PCI and virtio, and [`hifive1`](../boards/hifive1.toml) is SiFive's
HiFive1 Rev B with an FE310-G002. Tests that need another core or more memory make
the former with `riscv::qemu_virt()`; one compares the two.

[`miv`](../boards/miv.toml) follows the FreeRTOS SoftConsole demo for Renode.
The UART and both timers have a 66 MHz bus clock (`clock_hz`). Timers 0 and 1
drive PLIC sources 30 and 31. With `priority_bits = 0`, each source has fixed
priority 1 and the lowest source number wins a tie. The CoreGPIO input
port drives source 29. Switches 0 to 2 pull the corresponding inputs low
when pressed. The LEDs use the output port. There is no flash controller.
For older images that write `medeleg` or `mideleg` at startup, set
`legacy_delegation = true` in the board's `[core]` table.

### The Cortex-M cores

`target/arm/` has `cortex-m0`, `m0plus`, `m3`, `m4`, `m7`, `m23` and `m33`, with
the options a chip maker has (`Config` in
[`cortex_m.hpp`](../src/costar/target/arm/cortex_m.hpp)): FPU, MPU regions, SAU
and IDAU, priority bits, interrupt lines, bit-banding, and the M7's caches, TCMs and
single- or double-precision FPU.

- **Time.** Every instruction takes one cycle, whether its condition passes or
  not, and entering an exception takes none. Caches, wait states and the
  pipeline have no effect. SysTick and DWT's cycle counter count these cycles
  exactly. Results don't depend on the slices `run()` is called with.
- **One definition per instruction.** `decode()` turns code into a plain
  `Insn`, and `ops.hpp` has what each operation does as inline functions over a
  plain `State`. The interpreter calls them; code generated from an ELF can
  call the same ones, and the top of `ops.hpp` says how.
- **Speed.** Code is decoded once a page. Loads, stores and fetches go straight
  to host memory while a page is known to be accessible in the current mode, and
  so do exclusive accesses and the frames of exceptions. For devices the core
  remembers that they may be accessed. All of that belongs to the MPU's settings:
  an RTOS changes them with each thread switch, and finds what was known when it
  comes back to them. Changing the SAU forgets everything. Stores to decoded
  code, DMA and remapping make it decode again. A breakpoint is checked only
  where one was set.
- **SysTick is computed, not counted.** Its value is worked out when read, and
  the core stops at the cycle it reaches 0.
- **Exceptions** follow the Armv8-M pseudocode with v6-M's and v7-M's
  differences: escalation, derived faults, late arrival, tail-chaining, lazy
  floating-point stacking and the Security Extension.
- **Level lines.** An interrupt whose line is still high when its handler returns
  is pending again. If another of the same priority was already waiting, that one
  runs first, whatever their numbers. Arm leaves this open: the line is sampled
  during the exception return (Armv7-M ARM, B3.4.1), and at which point of it the
  processor notices isn't specified (B1.5.12; Armv8-M ARM, I_MBNG). Drivers that
  run on real chips need it, such as ST's and Zephyr's I2C with both ends on one
  chip.
- **What isn't there says so.** A lockup, an unpredictable instruction, or a
  register that would need something not modelled stops the machine with a
  message: single-stepping by DebugMonitor, AIRCR's `VECTRESET`. SysTick also
  runs in deep sleep, unless the chip stops the core's clock. Peripherals can't see whether an access was Secure.
- A `fault` trace gives the Cortex-M exception, PC and cause, including faults
  the firmware handles and recovers from. The core reports each kind at each
  PC once, up to eight per power cycle. A `warning` at reset reports a nonzero
  initial stack pointer when the word just below it is outside writable memory.
- **The Cortex-M7's caches** have no contents of their own: the core always reads what is
  in memory. Firmware sees their registers (`CCSIDR`, `CLIDR`, `CCR.DC`, the maintenance
  operations) and those of the TCMs and the peripheral port. What that hides is the
  classic mistake with DMA, so `core.cache_check = true` looks for it
  ([`cache_check.hpp`](../src/costar/target/arm/cache_check.hpp)): a `warning` says when
  DMA reads memory that the core wrote through a write-back cache and never cleaned, or
  when the core reads through the cache what DMA wrote since, without invalidating it. It
  is a check of what may go wrong: a real cache may have evicted the line in time. It goes
  by addresses, so it misses what a core and DMA do to one memory by two addresses. The
  warnings are the same for translated code and after a snapshot. With the check on, each
  access to cached memory takes the slow way.
- **Instruction TCM.** Clearing `ITCMCR.EN` on an M7 disconnects the core from
  its instruction RAM. On the boards here, core accesses there fault until
  firmware enables it again. The contents survive. The size is read-only,
  and the ECC controls read back without injecting errors.
- **Consoles.** Semihosting (console, clock, exit; no host files) and ITM's
  stimulus ports.

### Loops that wait

Most firmware spends most of its time in loops that do nothing but wait: for a flag
in a status register, for a timer's count, or until a register has counted down.
Both cores go round them many times at once (`target/loops.*`, and `loops.cpp` and
`follower.cpp` of each core). It changes speed only: cycles, registers, memory,
interrupts, traces and snapshots are those of executing every turn.

- **Noticing.** A core looks closer when the same instruction loads from a device
  three times within 10,000 cycles, or when a short loop whose instructions only
  count or wait jumps back. Translated code counts the turns of the latter.
- **Recording.** It executes one turn an instruction at a time. `Follower` tells
  `LoopRecorder` what each does. Every value is a sum of what registers, memory and
  devices held when the turn began, so at its end it is known what grows from turn to
  turn, by how much, and which comparisons decided where it went. Calls, the stack,
  counters in memory and masked interrupts are followed as well. An instruction that
  uses a value in another way, such as a shift, makes the loop one that is only the
  same while that value is.
- **Skipping.** `Loop::skip()` works out for how many turns all of that stays so, up
  to the next interrupt, deadline or horizon. It adds what they would have counted
  and lets their cycles pass. The last of them is executed, which leaves flags and
  temporary registers as they should be.
- **Devices.** `Peripheral::steady()` says what a register reads as until when, if
  nothing happens before and if reading it has no effect, not even the first time: a
  status register whose reading is part of clearing it is steady once it was read. A model
  that doesn't say so is asked every time, so a loop on its registers is executed as it is. The
  core's own counters (`CYCCNT`, SysTick, `mcycle`, `time`) are understood too, SysTick
  only while the chip gives the core a clock.
- **A deadline in every cycle** leaves no room to skip anything, as while the RP2040's DMA
  copies. A core that finds itself in such a loop tells the chip (`Chip::work_beside()`):
  the peripheral whose deadline is next may then do at once what it would do later
  (`Peripheral::work_ahead()`), if the loop reads nothing that shows it, no other core is
  awake and no other deadline comes before. The result is that of doing each thing at its time.
  An Arm core goes on recording a turn after such a deadline, unless something that the turn
  has loaded or stored was changed.
- **Several cores.** A core skips turns only within the time it may run by itself: up
  to where another core's instruction, its wake-up or the end of the quantum comes. It
  uses only memory that no other core uses, and registers that it may read at that
  moment. Loops with exclusive accesses are executed as they are.
- **The outside** acts between two runs, so a frame, a pin's level or a USB packet is
  seen in the first turn after it.
- **Not** with an observer or a watchpoint, and not in loops that use floating
  point, `SVC` or `WFI`. Those that can't be skipped are tried ever more rarely, and so
  are those that never have room for more than a few turns, as on a board that runs in
  slices of 50 ns.
  `Core::skip_loops(false)` turns it off, for tests.

### Several cores in one chip

A board file may list several cores, of the same or of different types and clocks:

```toml
quantum_ns = 1000          # how far one core may run ahead

[core.m7]
type = "cortex-m7"
hz = 480_000_000

[core.m4]
type = "cortex-m4"
hz = 240_000_000
held_in_reset = true       # until a peripheral lets it start

[memory.dtcm]              # only the M7 has it
base = 0x20000000
size = 0x20000
cores = ["m7"]
```

`cores` says who sees a memory, an alias or a peripheral, and `irq_cores` who gets its
interrupts; without them it's every core. So two cores can have different things at
one address. A model reaches one core's interrupts with `Chip::set_irq_of()`, holds a
core in reset with `hold_in_reset()`, and knows who is accessing it from
`core_index()`.

- **Order.** All cores run on one thread, one after the other. With a quantum of
  1 ns, every instruction of every core is executed in the order of the times they
  start at; at the same time, in board order. That is exact, and slow: the loop
  changes cores at each instruction.
- **Running ahead.** With a longer quantum, a core runs on alone up to the quantum's
  end. Before it does what another could notice, or notices what another did, it waits
  for its turn: at a peripheral, and at a page of memory that another core has used. So
  these accesses are in exact order at any quantum. Registers that each core has for
  itself, such as the RP2040's dividers, need no turn: `Peripheral::is_private()`. A
  core with nothing awake beside it runs on freely.
- **An instruction waits as a whole.** One that has to wait is executed again, so
  it asks for all of its accesses before it makes one that another core, or a peripheral,
  could notice: load and store multiple, pairs, unaligned and misaligned ones, exception
  frames, semihosting's arguments. Only a store multiple that begins in the core's own
  memory and ends elsewhere stores its first words there before it asks for the rest. It
  stores the same words again later, as the architecture allows. A
  model of a core does that with `Bus::claim()`.
- **What the quantum changes.** An interrupt or event that one core causes reaches
  another that is awake when the quantum ends, up to `quantum_ns` late. A core that is
  the first to touch a page after another has had it to itself waits until then too. So does
  one that is let out of reset while two others run, and a reset of the chip that
  firmware asks for while another core runs.
  All are decided by virtual time in the guest. The results differ between quanta, but
  never between slices, runs, hosts, or translated and interpreted code.
- **Memory that something else changes.** Reading flash needs no turn, so a core may
  have read ahead what is programmed or erased then. Every core, the one that asked for it
  too, sees the new contents when the quantum ends. A peripheral reads them back at once,
  and `Chip::program()` returns the time from which on the cores do, so that a flash
  controller stays busy until then. An alias that is mapped elsewhere (as what is at 0)
  changes at once for the core that asked, and for others when the quantum ends. What
  a hook or a plant stores to memory follows the same rule.
- **The end.** When firmware ends itself, the other cores go on to the end of the
  quantum, or to where they would have waited, and stop there. So what is left in memory
  and registers is the same in any slices, but it depends on the quantum: with 1 ns it is
  exact, with 1 us another core's own memory may be up to 1 us older or newer than the end.
  Exactness at a longer quantum would need a way back for a core that is already
  past the end: its stores go straight to memory, where nothing remembers what was there,
  and to log them would slow down every store of every run for the sake of its last
  microsecond. What reached a peripheral or another core is in order at any quantum.
- **Exclusives, events, code.** A store clears the other cores' exclusive monitors
  (LDREX/STREX, LR/SC), whichever address it reaches the memory by. An exclusive store asks for
  the reserved memory before it looks at the monitor, so it sees every store that came before it, and no
  later one. SEV wakes all cores. Code that one core writes is seen by
  another that is told so by a store, an event or an interrupt. Changing code that the
  other core is executing at that moment has no defined order, as on a chip.
- **DMA** of a peripheral follows the same rules through `dma_waits_until()`.

Two cores' private memories may be at the same address: a segment of the image that is for
there is loaded into each.

A system with one core has no epochs, and no page of its memory belongs to anybody. Its core
takes the same instruction paths, though: one with several accesses still asks for all of them
first, and always gets them.

`tests/target/cores_test.cpp` runs random programs on two cores, with shared memory,
exclusives, events and interrupts between them, at four quanta: each in several slices,
translated or not, and through snapshots, and compares all reports and the final state.
Others wait in loops for each other, for registers and for time, and are compared with
themselves without skipping.

**Tools.** GDB sees each core as a thread: `info threads`, `thread 2`, and breakpoints
that name the one that stopped. All cores stop together, a step steps the chosen core,
and `reverse-step` goes back on it. Memory is read and written as the thread that GDB looks
at sees it, with its own memories and registers. `monitor cores` shows each core's time and state.
While somebody looks, no core runs ahead, but what they do is the same. A core that waits
for the quantum's end may stay at its instruction for a step. Coverage adds the cores
up; an execution trace marks each line with its core.

**Not supported**: cores of different architectures in one ELF file; a CLINT or PLIC
for several RISC-V harts.

#### Two chips that aren't there yet

This is how two mixed chips would be described; neither has a board file, and the
register names are to be checked against the manuals when somebody writes it.

**STM32H745** (Cortex-M7 at 480 MHz and M4 at 240 MHz, RM0399). The chip file would
include the parts that the STM32H743 has and add the M4.

- *Memory.* ITCM and DTCM have `cores = ["m7"]`. The M4 sees SRAM1 to 3 at
  0x10000000 as well: an `alias` with `cores = ["m4"]`. Flash, AXI SRAM, SRAM4 and backup
  SRAM are shared. The M4 starts from bank 2, 0x08100000: its `vtor` parameter.
- *Starting.* Both cores start at reset if the option bytes BCM7 and BCM4 say so.
  Otherwise one is `held_in_reset`, and RCC_GCR's BOOT_C1 or BOOT_C2 releases it with
  `hold_in_reset()`. So flash's option bytes decide at reset.
- *Registers for each core.* RCC shows each core its own clock enables at the same
  offsets, and both sets at fixed ones (RCC_C1_ and RCC_C2_). A part is clocked if either
  core enables it; `core_index()` picks the set. EXTI has a mask for each core (C1IMR,
  C2IMR), and its lines go to one of them with `set_irq_of()`. PWR has a CPUCR for each,
  and a domain stops only when both cores let it.
- *Between the cores.* HSEM, the semaphores, tells readers apart by core and process, and
  has an interrupt for each core (HSEM1, HSEM2). SEV of one core can also be an
  interrupt of the other (CM7_SEV, CM4_SEV); the core already tells the chip of its SEV.
- *Interrupts.* Nearly all lines go to both NVICs with the same numbers, which is the
  default here. Only a few, such as the two window watchdogs' own resets, need
  `irq_cores`.
- *Images.* ST's tools make an ELF file for each core. They don't overlap, so an image
  could be a list of files that are loaded one after the other, with each file's
  symbols and line table. This is the only change to the engine.
- *Caches.* The M7's data cache isn't modelled. Firmware that forgets to clean it works
  here and fails on the chip.

**nRF5340** (application core M33 with TrustZone, FPU and DSP at 64 or 128 MHz; network
core M33 without them at 64 MHz).

- *Memory.* The cores have different maps. The application core's flash (1 MB at 0) and
  RAM (512 KB at 0x20000000), and its peripherals at 0x50000000 (Secure) and
  0x40000000, against the network core's flash (256 KB at 0x01000000), RAM (64 KB at
  0x21000000) and peripherals at 0x41000000. Each entry names its core. The network core
  also sees the application core's RAM, where the two share buffers, unless DCNF or SPU
  closes it.
- *Starting.* The network core is `held_in_reset`. The application core's RESET has
  NETWORK.FORCEOFF, which calls `hold_in_reset()`.
- *Between the cores.* An IPC peripheral each, with 16 channels: a task of one raises an
  event of the other. A model with two parts that find each other by name, whose
  interrupts have `irq_cores`. MUTEX is shared by both.
- *Interrupts.* No line goes to both cores, and the same number means different
  things: every peripheral has `irq_cores` with one core.
- *Models.* The nRF52's serial parts, timers, RTC, GPIOTE and radio carry over with new
  registers around them; DPPI replaces PPI, one for each core. The radio belongs to the
  network core. The Secure and Non-secure addresses of a peripheral are one part and an
  alias, and SPU decides who may use which.
- *Images* are one for each core, as above. A quantum of a microsecond is far below the
  time between two messages through IPC.

### Translated code

The interpreters run 100 to 200 million instructions a second. For longer runs
`target/translate/` turns a firmware's functions into C++, which the host's
compiler makes into a shared library that the same core runs. It changes speed
only: time, traces, interrupts, breakpoints and snapshots are those of the
interpreter, instruction by instruction, and a snapshot of either goes on in the
other.

```
ELF ─Frontend::decode→ blocks ─program.cpp→ C++ ─Compiler→ library.so ─Cache→ Tier, in Hart or CortexM
```

- **One definition per instruction.** Generated code calls `ops.hpp`, as the
  interpreter does. A frontend says which registers each instruction reads and
  writes and where it goes; `program.cpp` keeps registers in local variables
  between the places that need them in memory. `costar` has a copy of the
  headers that it compiles with.
- **Cycles.** A function gets the cycles left. At the start, in every loop and
  after every call it checks that they suffice up to the next such place;
  otherwise it returns, and the interpreter does the rest. After a load or store
  that reached a peripheral it returns if the core has to look at something, such
  as an interrupt. The same goes for instructions that mask interrupts on Arm.
- **The interpreter stays in charge.** It enters a function where one begins,
  and executes whatever isn't translated: code without a function symbol or that
  is copied to RAM, exception returns, `WFI`, and code whose bytes aren't those
  of the ELF file. `Tier` compares them before a function first runs, and again
  after a write to it. A function with a breakpoint is interpreted, and so is
  everything while there is an observer (coverage, traces).
- **Arm's flags** are set far more often than used, but have to be right
  wherever a function returns. Such an exit finds them out from the operands of
  the instruction that set them last; functions only keep track of which one
  that is (`Instruction::later`).
- **Memory.** Loads and stores go directly to one window of RAM and one of
  read-only memory, the largest parts that the MPU or PMP allows; on Arm those
  relative to SP go to the part that the stack is in. The core does the others.
  With watchpoints there are no windows. The constants that Arm compilers put
  behind a function count as its code.
- **All or nothing.** Functions run only while all of their pages may be
  executed. So firmware with Secure and Non-secure code in one ELF file is only
  interpreted.
- **The host's stack** holds a frame for each nested call, up to 128 KiB. Below
  that the interpreter takes over.

| `translate` | |
|---|---|
| `"auto"` | The default in scenarios: use the cache, else interpret, and compile in the background: after 20 million instructions the functions that most of them were in, and after 100 million everything. |
| `"wait"` | Compile first, then run. |
| `"off"` | Interpret. |

It is a machine's key in a scenario, and `--translate` of `costar run` and
`costar test`, which goes first. `costar translate <scenario.toml | DIR>...`
fills the cache without running anything, for CI; it fails if some firmware
can't be translated. Without a compiler, or without symbols in the ELF file, the
interpreter goes on, and costar says so once on stderr.

To know which functions those are, `System` notes where the program is every
10,000 instructions. They are a library of their own, in the cache as well: the
next run begins with it if there is none with everything. What it calls that isn't
in it is interpreted.

The cache is `~/.cache/costar` (`XDG_CACHE_HOME`; `%LOCALAPPDATA%` on Windows).
An entry's key is a digest of the firmware, the core's configuration, the
translator, the compiler and its options.

| Variable | |
|---|---|
| `COSTAR_CACHE_DIR` | Another directory. |
| `COSTAR_CACHE_SIZE` | Its limit in MiB (512). What wasn't used for longest is deleted first. |
| `COSTAR_CXX` | The compiler, with arguments if need be. Otherwise it is the first of `c++`, `g++` and `clang++`. |

The cache holds code that costar will run, so its directory has to belong to the
user and be closed to others; costar refuses it otherwise. A library is loaded
only if its manifest has the right key and its checksum is right. Entries are
renamed into place, and one process compiles while others that want the same wait
or interpret.

### Debugging

`GdbServer` speaks GDB's remote protocol for a system of any architecture:
registers with `target.xml`, memory, breakpoints, watchpoints, steps, and
`monitor` commands for virtual time. Time stands still while the system is
stopped. Reading a peripheral's registers from GDB has no side effects.

A step is one cycle, not a stretch of time: above 1 GHz several instructions
start in the same nanosecond, and GDB stops between them like between any others.
The past is kept in the same way, by time and cycle.

With `History` around the system, `reverse-step` and `reverse-continue` work
too. It keeps snapshots and whatever arrived from outside, and goes back by
restoring one and running forward again. Effects that the outside has already
seen are not repeated.

```
costar_run_elf --board qemu-virt --gdb 3333 firmware.elf
riscv-none-elf-gdb firmware.elf -ex 'target remote :3333'
```

In a scenario, `costar run --gdb PORT` does the same for one machine of a world (§7).

`--board` also takes `lm3s6965evb`, and `cortex-m0` to `cortex-m33` for such a
core with nothing but memory. On the Cortex-M cores a watchpoint sees what an
exception does to the stack too. It stops after the handler's first instruction,
because entering an exception takes no time of its own.

### Coverage and traces

`Core::observe()` takes an `InstructionObserver`, which is told about every
instruction. It costs nothing when there is no observer: the RISC-V core has a
second copy of its loop for this, and the Cortex-M cores run one instruction at a
time. `coverage.hpp` has two:

- `Coverage` counts how often each instruction ran and each conditional branch
  was taken. With the ELF file's DWARF line table (versions 2 to 5) it writes
  an lcov tracefile for lines, functions and branches. The binary is the one
  that ships, without instrumentation.
- `ExecutionTrace` writes a line of text for each run of instructions without
  a jump: cycle, addresses, function and source line. A loop whose body has no
  other jump takes one line, with a count. Others make it long: 15 ms of
  firmware can be megabytes.

```
costar_run_elf --coverage firmware.info --trace firmware.trace firmware.elf
genhtml firmware.info -o coverage
```

A function's count is how often its first instruction ran. If the compiler puts
a loop right there, as it does with a wait for a UART, each round counts.

`costar run --coverage` and `--execution-trace` do this for the machines of a
scenario, and `costar test --coverage` for all of them together (§7).

`observe()`, `set_watchpoint()` and `watch_hit()` are optional for a core. The
defaults say that it can't; GDB then falls back to stepping for watchpoints.

### Profiles

`Profile` is an observer too, so its times are exact, not sampled: it sees every
instruction, and follows the stack at every call and return. It needs symbols, but
no frame pointers and no unwind tables. A call leaves a return address, and ends
when execution comes back there with the stack pointer it began with. Another jump
out of a function is a tail call: the new function takes the old one's place.

Interrupts are kept apart from what they interrupted, and so are the threads of
Zephyr and FreeRTOS, which `threads.*` finds in the RTOS's own variables. Their
names are the RTOS's, if it keeps them (`CONFIG_THREAD_NAME`), or else the thread
variable's; threads of one name are added up. This needs the RTOS's debug
information; without it the threads share one stack, which then only shows the
functions that called each other.

| File | Contents |
|---|---|
| `*.folded` | `machine;thread;main;work 1234`: the nanoseconds in the last function itself, for each call stack; for `flamegraph.pl --countname ns`, inferno or speedscope |
| `*.json` | a timeline for Perfetto: a process for each machine, with a track for each thread and interrupt and one for sleep; calls shorter than 1 µs aren't there (`--profile-shortest-us`) |
| other | tables: time asleep, time by thread, interrupt and function, instructions by class, and each interrupt's latency, from pending to the handler's first instruction |

Latency is known for interrupts that the core itself sees becoming pending. For lines
that go through a RISC-V CLIC, only the time in handlers is. What interrupt the
core sleeps through is in the latency, in nanoseconds of virtual time.

With several cores each has a table, a set of tracks and a first line of its stacks
(`pico;core1;main;...`) of its own, and time in which it was held in reset counts as
asleep. FreeRTOS's and Zephyr's threads are found on whichever core runs them.

A profiled run has the same trace as any other. It is slower, since every
instruction is looked at, as with coverage.

### Hooks

A hook says what to do when firmware comes somewhere (`hooks.*`): a call of a
function, an instruction, an access to a variable, the entry to an interrupt's
handler, or an access to a peripheral's register. It is noted in the trace, and can
be more: `return` has a function return a value without being executed, to let
`k_malloc()` or a driver fail, and `registers` changes the CPU's.

- Hooks take no virtual time. A run with hooks that only log is otherwise the run
  without them, so they can be added to look at a failure.
- Functions are given by name, with `*` and `?` as wildcards. With debug
  information, records have the arguments' names and values by their types: `10`,
  `MODE_RUNNING`, `"text"`. Without it they have the first four registers that
  arguments are in, whatever they hold.
- What the compiler inlined is not called, and so isn't seen.
- `return` puts the result where the ABI has it, by the function's debug information:
  an `int` in `a0` or `r0`, a `float` with a hard-float ABI in `fa0` or `s0`. Without
  that information it can't tell on a hard-float chip, and says so, as for a struct.
  What handles an exception can't return this way, as it has no caller. The same goes
  for a client's `return_from_call()`.
- Hooks act place by place, in an order that nothing else changes: not translated
  code, how a run is cut into slices, a snapshot or a debugger.
  1. The program is at an instruction that a hook waits for. The returns of calls
     that end there come first, then the hooks of that instruction, in the order in
     which they were added.
  2. The first that leads the program elsewhere, by `return` or by setting `pc`, ends
     that place. Hooks after it aren't told and count nothing. Where it leads is the
     next place, if a hook waits there, with nothing executed between.
  3. Once a place is over, what was added or removed meanwhile takes effect, also
     for the next one. So the function that `Hooks` tells may add and remove hooks,
     also the one it hears about: all that there were have that place first.
  4. What that function does itself, such as reading a peripheral's register, isn't
     an access of the firmware, and no hook is told.
- A debugger's breakpoint at such a place stops there once, and so does a session's
  `run_to()`. Hooks that only tell have told by then; the first that changes the
  machine, and those after it, act when the program is let go on.
- What a client does at such a stop comes before the instruction. A hook that it adds
  there has this place too, after those that were there; one that it removes and that
  hasn't been told isn't. After `return_from_call()` the program is where the call
  returns to, and that is the next place.
- With `returned` (and `log_return`) a hook waits for the call to return. If it sets
  registers too, `returned` alone decides when: once the call has returned that.
- If hooks lead in a circle in which nothing changes any more, neither registers nor
  how often a hook with `skip` or `times` has seen its place, the machine stops with a
  message that has two of the addresses. It also does after 10,000 places in a row
  with nothing executed.
- A hook on a variable shows the watched bytes that were accessed, to the end of
  their word. So 3 bytes at an odd address are those three.
- Accesses are named after the model's registers, or the SVD file's, with its
  fields and the function that did it: `write uart0.CR1 = 0x200d (UE=1 RE=1 ...) in
  uart_init`. One that repeats itself in a loop is noted once, and then after 10,
  100, 1000 times. A register that nobody named is `uart0+0x8`, also in a pattern.
- Each `[[hook]]` has the label `hook`, and its name (or `hook 1`) before the text.
  `log_calls` and the command's options have the labels `call`, `return` and `access`.
- `[[expect.call]]` is a hook with an expectation. It comes before every `[[hook]]`,
  and so do `log_calls` and, first of all, the command's `--log-calls`: they see a call
  that a hook then answers. With `returns`, what the hook answers is what the call
  returned.
- A jump to a function's first instruction is a call of it. So a function that begins
  with a loop, such as `1: subs r0, #1; bne 1b`, is called again on every turn: nothing
  tells such a turn from another call by the same caller. Its `times` and `skip` count
  turns.
- They are part of the machine's state, so save points, clones and state files have
  them.
- With several cores a hook is for all of them, and a record's text starts with the
  name of the core that came by: `core1: k_sem_give(sem=...)`. No core runs ahead of
  another while there are hooks, so the records are in order. An instruction that has to
  wait for another core is told about once, before it waits. Each core has a place, a
  circle and calls of its own; `skip` and `times` count what all cores do together. If a
  debugger has stopped one core before a hook that changes the machine, hooks that a
  script adds or removes at another core's place wait until the first has met the rest,
  or was put in reset. What the client itself adds or removes at the stop doesn't wait.

They are breakpoints and watchpoints of the core (`System::set_breakpoint()`), of
which each knows whether a hook or a debugger wants it, and stays while either does.
`Hooks` counts how many hooks want each. After an instruction the core tells all
accesses that it made to watched memory (`Core::watched()`), as a store of several
registers makes. Accesses to a peripheral go through a `Peripheral` put in front of
it. So nothing is checked while there are none. Every core has the same breakpoints and
watchpoints; which hook, or whether the debugger, wanted a stop is decided by the core
that made it. What a script does to the hooks while it is told about one happens as soon
as no core is inside an instruction, or has hooks left to meet (`StopHandler::stands()`).
Before a core runs on from a stop, `StopHandler::resumes()` tells it those that are left.
Where a core stands is known by the cycles in which it executed something
(`System::executed()`), as its clock goes on while it waits.

### Registers without a model

Firmware that uses a peripheral which costar has no model of stops the machine
(§16). To let it go on, a board file or a scenario's machine has `unmodelled`. It is
about addresses where the board has nothing: a write to flash stays a bus error.

| Value | An access to a register that no model has |
|---|---|
| `"stop"` | stops the machine, or is a bus error where the chip has nothing: the default |
| `"warn"` | reads 0 until it is written, then what was written; the first read and write of each register is in the trace, as `unmodelled` |
| `"svd"` | the same with the names and reset values of the chip's SVD file, `svd`; bits it calls read-only stay as they are. An address it doesn't have stops the machine |

costar ships no SVD files, as their licences differ; the chip's vendor has them.
With `svd` alone, only the names are used, in logs and messages.

Firmware that waits for a flag needs more, and a stub in the board file can say it
without code:

```toml
[peripheral.sensor_hub]
type = "stub"
base = 0x40020000
size = 0x400
registers = [
  { name = "ID", offset = 0x0, value = 0x1234, writable = 0 },   # a constant
  { name = "CTRL", offset = 0x4 },                               # reads what was written
  { name = "STATUS", offset = 0x8, set = 0x1, after_reads = 3 }, # bit 0 is 1 from the 4th read on
  { name = "READY", offset = 0xc, set = 0x80, after_us = 50, after_write = "CTRL" },
]
```

`clear` is like `set` for bits that become 0. `after_write` starts the count at a
write to another register. An offset that isn't listed stops the machine, unless the
stub has `others = "zero"`.

### Tests

`costar_target_tests` needs no tools and no firmware. It replays a committed
program of random instructions with the state that QEMU ended in, and compares
translated code with the interpreter on them if there is a C++ compiler.
`loops_test.cpp` runs random programs that wait with and without skipping, and holds
every board's models to what `steady()` says after random writes, erases, transfers and
conversions, with serial partners that answer and clocks that stop: a new model that says
something wrong of its registers fails there. The other tests are registered in CTest, with
the label `riscv` or `arm`, if CMake finds their tools:

| Tests | Compare with | Needs |
|---|---|---|
| `riscv_freertos` | the kernel's own demands | `COSTAR_RISCV_GCC` |
| `riscv_gdb` | what a real GDB shows | and `COSTAR_RISCV_GDB` |
| `riscv_coverage` | `addr2line` | `COSTAR_RISCV_GCC` |
| `arm_gdb` | what a real GDB shows | `COSTAR_ARM_GCC` and `COSTAR_ARM_GDB` |
| `arm_coverage` | `addr2line` | `COSTAR_ARM_GCC` |
| `riscv_random`, `riscv_time` | QEMU: states, and virtual time with `-icount` | `COSTAR_QEMU_RISCV32` |
| `riscv_tests` | riscv-tests | `COSTAR_RISCV_TESTS`, a checkout |
| `riscv_arch_test_0` to `_7` | riscv-arch-test, with Sail as the reference | `COSTAR_RISCV_ARCH_TEST`, `COSTAR_SAIL_RISCV` |

QEMU differs from the specification in places, where costar follows the
specification: a misaligned AMO raises cause 6 (QEMU: 4). A timer interrupt is
taken as soon as `mtime` reaches `mtimecmp`; QEMU takes it one instruction later.

For the Cortex-M cores, [`tests/target/arm/`](../tests/target/arm/) compares with QEMU 10.2.

- `conformance/generate.py` makes random programs for each architecture, and
  compares registers, flags and memory block by block. `data/` has a corpus
  with QEMU's results, so the tests need neither QEMU nor a compiler;
  `build.sh` makes it again.
- `programs/` are exception, fault, MPU and TrustZone programs, compared by what
  they print. `freertos/` is FreeRTOS with its own `ARM_CM4F` port, with and
  without tickless idle.
- `core_test.cpp` checks what QEMU can't show: the cycle of each interrupt,
  lines, breakpoints, code that changes, snapshots.
- `zephyr/suites.py` builds Zephyr's kernel suites for the micro:bit,
  LM3S6965EVB, MPS2 AN386 and AN521, and compares each case's verdict and
  duration with QEMU's `-icount`. `-DCOSTAR_ARM_ZEPHYR_TESTS=ON` adds it to
  ctest.

QEMU 10.2 differs from the cores in these places. Except for the first, they
follow the architecture where it doesn't, and the generator avoids them:

- An interrupt whose line is still high when its handler returns competes at once,
  so of two such lines with the same priority only the lower number ever runs. The
  architecture allows that too.
- STREX also compares address, size and value with the LDREX; one with the
  monitor clear doesn't fault if unaligned.
- A trapping SDIV or UDIV undoes an earlier write to its destination.
- It executes CBZ on Armv6-M, DSP instructions on a Cortex-M3, and LDAEXD and
  STLEXD on Armv8-M.
- CCR.BFHFNMIGN isn't implemented. A Non-secure access to Secure memory doesn't
  set SFAR.
- MSR CONTROL_NS doesn't write FPCA; FPCCR has v8-M's UFRDY on v7-M; ICSR has
  RETTOBASE on v6-M.

## 16. STM32 boards

A target binary, the ELF that would be flashed, runs on a board: a core, memories
and peripherals at the chip's addresses. costar ships the STM32F4 Discovery
(`stm32f4_disco`), the Blue Pill (`stm32_min_dev`) and Nucleo boards of ten families
(`nucleo_f401re`, ...; "The families" below). Firmware needs no changes and no
knowledge of costar: ST's HAL and Zephyr's drivers run as they are.

### Board files

A board is a TOML file ([`boards/`](../boards)), read by `load_board()`
([`board_file.hpp`](../src/costar/target/board_file.hpp) has the format). A board
includes its chip's file, and a chip can include a relative's:

```toml
include = "chips/stm32f407xg.toml"

[peripheral.rcc]
hse_hz = 8_000_000          # the crystal

[peripheral.spi1]
cs = "gpioe.3"              # the chip select pins on this bus

[peripheral.eth]
remove = true               # a part this board doesn't have
```

- Tables with the same name are merged, key by key; the including file wins.
- Errors name the file and line. So do overlapping addresses and unknown keys; a
  parameter that a peripheral type doesn't have is refused when the board is
  built. So is an STM32 part whose clock RCC chooses by its name (a USART, an I2C, an
  ADC, ...) under a name that the family's RCC doesn't know.
- A scenario says `board = "nucleo_f401re"`, or `board = "mine.toml"`. It is looked
  for beside the scenario, in the `--images` directories, and among costar's own
  boards (`find_board()`): `share/costar/boards` beside the installed program, or
  the source tree of the build. A program of your own that links costar isn't
  installed beside those. `costar_add_scenario_tests()` and the Python client tell
  it where they are; by hand, pass `--images <prefix>/share/costar/boards` (and
  `parts`).

[`stm32_and_freertos.toml`](../tests/target/scenarios/stm32_and_freertos.toml) has
the ELF file of a Nucleo F401RE beside a FreeRTOS image built for the host, joined
by a UART.

[`tools/boards/from_devicetree.py`](../tools/boards/from_devicetree.py) writes a
board file from a Zephyr build's devicetree, or compares one with it
(`--check`). The devicetree doesn't say how DMA requests are mapped or what a
timer can do, so that comes from the chip files. For a chip that costar has no file
for, it starts from the most similar one of the series: it changes the memories, takes
away the parts the devicetree lacks, with their wake-up pins and the aliases of memory
that isn't there, adds those it has more, and says in comments what to look up in the
reference manual. `boards_devicetree_test.py` does so for seven such chips (F030,
F302, G031, G431, L053, L452, L496), and costar loads the files. On a WB the
devicetree leaves out the memory that the radio core's firmware takes, so there the
board file may have more flash and SRAM, at the same addresses.
`from_devicetree_test.py` tests the tool itself, without Zephyr.
[`tools/boards/svd.py`](../tools/boards/svd.py) reads the vendors' SVD files, which costar
doesn't ship: it names the registers in a trace (`--names`), and compares names,
offsets and reset values with the models (`--check`). It lists the errors it
knows in the SVD files, with the reason for each.

### What the models do with a mistake

| Access | Result |
|---|---|
| A peripheral whose clock is off | Reads 0, writes nothing, as on the chip, and traces a `warning`: once per register until the clock starts or the part is reset |
| An offset without a register | The same |
| An address where there is nothing | A bus fault, from the core |
| A mode the model doesn't have | `unsupported`: the machine stops and says what was asked for |
| A circular DMA stream that its request never leaves alone, as when `PAR` isn't the register that ends it | `unsupported`: on the chip it would copy for ever |
| A part the model doesn't have (`stm32-not-modelled`: FMC, LTDC, DCMI, SAI, ...) | The first access stops the machine |

### The outside

Each peripheral is a device with costar's usual conventions, so wires, device
models, plants and inputs work as they do for Zephyr's costar drivers (§5).

| Part | Device |
|---|---|
| USART | Channel; one frame per byte, sent when its start bit goes out. Bytes that arrive in one frame are received at the bit rate, each as its start bit comes; the line is busy (`BUSY`) until the end of its stop bit, and `IDLE` and the receiver's time-out, which is two samples longer than `RTOR` says, count from there. A frame in which the receiver is switched off is lost. A break (`SBK`, or `SBKRQ` of the newer one) is a frame of its own, longer in LIN mode, which detects one, too. It is sent as it begins: the receiver has its byte, with `FE`, a frame later, `LBD` or `LBDF` when the line goes high, and what follows after that. On a wire with a bit rate a frame arrives as it ends, so all of this is as much later. |
| CAN | Channel; the frames of the Zephyr driver. On a `[[can]]` bus, bxCAN's error counters, error codes, bus-off and arbitration losses are the bus's. |
| USB OTG FS and HS | Channel; a cable's end for `[[usb]]`. Device mode at full speed, including OTG_FS on the F746, F767, H743 and H753. The HS core's DMA is absent. |
| USB FS on the WB55 | Channel for `[[usb]]`. The device controller uses packet memory and eight endpoints. |
| I2C, SPI | Channel; the requests of `costar_i2c.h` and `costar_spi.h`. The I2C controller sends each byte as a request that holds the bus (`COSTAR_I2C_MSG_HOLD`), and stretches the clock until it is answered. A SPI answer must arrive before the data frame ends: over a wire that takes no time, or no more than half a data frame's. As a slave, the controller answers when the last data frame begins (`costar_spi.h`), and a request without data, such as the end of a chip select, at once; that end drops what is left of a request that isn't over. A master's data that isn't a whole number of the slave's data frames stops the machine. An I2C slave that is turned off or reset in the middle of a request lets go of the bus: the master reads 1s, or has its byte refused. A master that is turned off or reset in the middle of a transaction ends it with a stop. |
| Ethernet | Channel; frames without FCS. `<name>-phy` register 0 pulls the cable out. |
| GPIO | Registers: 0 the inputs, 1 the outputs, 16 to 31 one pin each (2: released) |
| ADC, DAC | Registers: a channel each, in millivolts |
| COMP on the WB55 | Registers. Input 16 × port + pin sets a voltage in millivolts (PA0 is 0). Write 0xFFFFFFFF to follow the pin again. Outputs 128 and 129 give the two comparator levels. |
| Timers | Registers: PWM outputs as period and pulse in nanoseconds, capture inputs, an encoder's position |
| SDIO, SDMMC | None: the card is part of the board (`card_mb`) |
| QUADSPI | None: the flash chip is part of the board (`flash = "n25q128a"`) |

By default, a v2 USART ignores writes to the baud rate register (`BRR`) while
`CR1.UE` is set. Some firmware written for Renode sets the divisor after
enabling the port. To accept that sequence on USART2, put this board file
beside `nucleo_h753zi.toml` and select it in the scenario.

```toml
include = "nucleo_h753zi.toml"

[peripheral.usart2]
allow_brr_while_enabled = true
```

The new divisor applies from the next frame. A byte already on the wire
finishes at the previous rate.

### Time

Bit times, conversions, DMA, flash programming and erasing, and oscillators
starting take the time the registers and the datasheet say, in virtual time. The
clock tree is whole: a timer, a UART or the RTC runs at the rate that RCC's
registers give it.

**STM32F746G Discovery.** The `stm32f746g_disco` board has a 25 MHz crystal
and 8 MiB of SDRAM at `0xC0000000` after FMC initialization. DMA2D can copy,
convert and blend pixels. LTDC models scan timing and checks the frame buffer
without displaying it. DCMI and SPDIFRX allow driver setup and stop the machine
on capture. The touch controller and audio codec are absent.

### The families

Families share a model wherever the hardware is the same, whatever the chips are
called: a chip file says which model a part has, and how it is laid out.

| Family | Boards | Core | What is its own |
|---|---|---|---|
| F0 | `nucleo_f072rb`, `nucleo_f091rc` | M0 | DMA channels with remap bits in SYSCFG, or `CSELR` (F091); a small ADC |
| F1 | `nucleo_f103rb`, `stm32_min_dev` (F103C8) | M3 | `CRL`/`CRH` pins, AFIO, the RTC that is a counter, BKP, the first ADC; the USART, I2C, SPI, bxCAN and timers of the F4 |
| F3 | `nucleo_f303re` | M4F | The F1's clocks and flash, ADCs with ranks |
| F7 | `nucleo_f746zg`, `nucleo_f767zi`, `stm32f746g_disco` | M7 | The F4's clocks, flash, DMA, ADC, bxCAN, SDMMC and Ethernet; the newer USART and I2C with clocks of their own, LPTIM, QUADSPI |
| G0 | `nucleo_g071rb`, `nucleo_g0b1re` | M0+ | EXTI with a pending register for each edge, DMAMUX, interrupts that parts share (`ITLINE`), RTC and TAMP; FDCAN (G0B1) |
| G4 | `nucleo_g474re` | M4F | DMAMUX, five ADCs, four DACs, FDCAN, QUADSPI |
| H7 | `nucleo_h743zi`, `nucleo_h753zi` | M7 | Three PLLs and three domains, two flash banks of 256-bit words, DMA behind DMAMUX, BDMA, MDMA, SPI with transfers of a set length, 16-bit ADCs, FDCAN, SDMMC and Ethernet with their own DMA, QUADSPI, semaphores |
| L0 | `nucleo_l073rz` | M0+ | MSI, flash that erases to 0, data EEPROM, `CSELR` |
| L4 | `nucleo_l476rg`, `nucleo_l432kc` | M4F | MSI, two PLLSAI, `CSELR`, stop 0 to 2, standby, shutdown, QUADSPI, bxCAN |
| WB | `nucleo_wb55rg` | M4F | The L4's clocks and power, DMAMUX, semaphores. Six IPCC channels each way, with receive and send interrupts for the first core. The second core is absent, so sent messages stay pending |

The STM32H743 and H753 keep the two issue override bits in the AXI
interconnect's `TARG7_FN_MOD` at `0x51008108`. This lets startup code apply
the SRAM erratum workaround. It does not change bus timing.

**H753 CRYP.** The AES engine supports ECB, CBC, CTR, GCM and CCM with polling,
interrupts and DMA. Block timings are approximate, and saved context registers
use the model's own representation. DES and triple DES stop the machine.

**Low power.** One table for each family says what goes on in each mode, from run to
shutdown: [`modes.hpp`](../src/costar/target/stm32/modes.hpp). RCC, PWR, the RTC and the
independent watchdog all go by it.

- Stop mode stops the clocks of the core, SysTick and every part whose clock comes from a
  bus. What still has a clock goes on: the RTC on LSE or LSI (on the HSE it stands still),
  the independent watchdog, LPTIM on LSE, LSI or the pulses of its input, and a USART,
  LPUART or CEC on HSI or LSE, or an I2C on HSI, that is allowed to wake the chip. In an L4's
  or WB's stop 2 these are LPUART1, I2C3 and LPTIM1. An EXTI line wakes it,
  with the clock that the family has after stop (HSI, or MSI) and the PLL off, before the
  interrupt's first instruction. An L4 in low-power run enters stop 1 for stop 2.
- Standby loses the registers and the SRAM, except the backup domain and what `RRS` asks to
  keep (SRAM2; all of a G0's), and ends in a reset with `SBF` set, by a wake-up pin, the
  RTC, the watchdog or the reset pin. `SBF` stays through other resets until firmware
  clears it.
- Shutdown also loses that memory and stops the LSI, and with it the watchdog and an RTC
  that runs on it. A wake-up pin, an RTC on the LSE or the reset pin ends it.
- The option bytes `nRST_STOP`, `nRST_STDBY` and `nRST_SHDW` make a mode a reset, and
  `IWDG_STOP` and `IWDG_STDBY` hold the watchdog in it. A mode that a chip doesn't have
  (`LPMS` = 2 on a G0 or G4) stops the machine.

This is for the families above but the F4, F7 and H7. The table has one entry for these
three: every mode sleeps with the clocks running, and standby is a `warning`.

**A part without its clock** does nothing, whether stop mode took the clock or an enable bit
in RCC (this also on the F4, F7 and H7): `Model::works()` is the one place that says so.
Pulses, frames, triggers and DMA requests that reach it then are lost. What it was at (a
byte, a conversion, an interval of a copy by DMA) stands still and takes the rest of its time
when the clock returns. A part that works with a clock of its own can still be written while
that one is off: what firmware ends then, such as a time-out by `RTOEN` or a transfer by `PE`,
doesn't come back with the clock. A timer that finds an input at another level than before
sees an edge then, and a break input takes the outputs away even without a clock. Where a
part has a kernel clock of its own, each half of it goes by the clock that it needs:

- The older ADCs measure at the end of the sampling phase, so a clock that stops after it
  leaves the result alone. The newer ones work by the clock that `CKMODE` chooses. The sample
  that a pause cuts off is taken again, with those of its rank that oversampling had added up
  since the last start, and what an injected conversion or `TROVS` had kept stays.
- An SPI slave's data frame goes out as it is when it begins, and is received if there is a
  clock when it ends: the master reads ones from a slave without a clock. This is for a
  request that finds the slave with a clock. One that comes while it has none, or is off, is
  lost as a whole, with a `warning`: the master reads ones, and the slave receives nothing of
  it, even if its clock returns before the last frame. An H7's slave runs
  on SCK alone and does both without any clock (RM0433, 50.4.1). Its flags are up to date, but
  its interrupt and its DMA requests wait for the bus clock.
- FDCAN's timestamps and the window watchdog keep the part of a count that they were at when
  the frequency changes.
- An OTG controller without its clock is off the bus, as if it was unplugged, and notices only
  VBUS.

**A change of clocks** reaches all parts in the same instant. RCC first gives each its bus's
clock, then each follows with what it counts (`on_clock`, `clocks_changed`), and only after
all did does one act on another (`clocks_settled`): DMA serves the requests that waited,
timers and LPTIMs look at their inputs. So the order of the parts in the board file doesn't
matter, and after stop mode DMA reads a UART that has its clock back.

**A CRC on SPI.** With `CRCEN` it follows the last data frame that DMA writes, or without
transmit DMA the last one that DMA reads, and firmware needs no `CRCNEXT`; as a slave too.
On the F0, F3, F7, L4, G0, G4 and WB circular DMA has a CRC for each round. With circular DMA that
only receives, and on the F1, F4 and L0 with any, a CRC stops the machine: the manuals rule the
one out and don't describe the other. The H7's CRC follows `TSIZE` data frames, whoever moves them.

**A wake by a UART.** With `CR3.WUS` = 2 `WUF` comes with the start bit, with 3 with the whole
byte, and with 0 with a byte that is the UART's address; `RXNE` comes with the whole byte. For
that a UART with `UESM` receives a byte a frame's time after it was sent; without `UESM` it has
it at once. `WUF` is also set awake, but gives an interrupt only in stop mode. (The manuals of the
F0, F3, H7, L0 and L4 say so; those of the G0, G4 and WB leave it out.) After a wake on the MSI the HSI is off, so firmware that wants that byte from a UART
on the HSI switches it on within the byte.

**Option bytes.** On the G0, G4, L4 and WB, `OPTSTRT` programs them, and they act once
`OBL_LAUNCH`, or the end of standby or shutdown, has loaded them. The flash's banks, the size
of its pages, the write protection and the busy flags go by the loaded ones: a G4 with
`DBANK` = 0 has one bank of 4 KB pages. Exchanged banks (`BFB2`, `nSWAP_BANK`), a watchdog
that starts by itself (`IWDG_SW`, `WWDG_SW`) and PCROP stop the machine. Read protection and
the boot options do nothing. `SRAM2_RST` has each system reset erase SRAM2 (a G4's CCM
SRAM); that is how ST delivers the WB (RM0434, 3.4.1), and only the WB. A power cycle of the
machine brings the board file's back.

**Flash with ECC.** A double word of a G0, G4, L4 or WB is programmed once, also with ones:
until its page is erased, only zeros may follow (`PROGERR`). Resets and snapshots keep that; a
power cycle of the machine forgets it for the double words that hold ones. The second bank of a
G4 is at 0x08040000 whatever its size, so a board with less than 512 KB has a gap there. An
erase or a store that reaches no memory of the board is an error in `SR` and a `warning`.

**The LSI through a reset.** A reset clears `LSION`. On the L4, G4, G0 and WB an RTC that
runs on the LSI keeps it on, so its time goes on; on the F0, F1, F3 and L0 only an RTC on the
LSE does, and firmware has to switch the LSI on again.

**What a DMA reaches on the F7 and H7.** A part's own DMA reaches only what the manual's bus
matrix connects it to. Anything else is a transfer error, as on the chip, and a `warning` names the
address.

| Master | Reaches |
|---|---|
| F7 DMA2 | everything but the ITCM RAM |
| F7 DMA1 | by its memory port the memories but the ITCM RAM; by its peripheral port only APB1 |
| F7 Ethernet | the memories but the ITCM RAM; no peripherals, nor the backup SRAM among them |
| H7 MDMA | with `TBR.SBUS` or `DBUS` set only the TCMs, in items of up to 32 bits; else everything but the TCMs and AHB2 |
| H7 DMA1, DMA2 | everything but the TCMs |
| H7 BDMA | D3 only: SRAM4, the backup SRAM, AHB4 and APB4 |
| H7 SDMMC1 | D1's memories only |
| H7 SDMMC2 | everything but the TCMs and D2's peripherals |
| H7 Ethernet | as SDMMC2, but nothing in D3. RM0433 has the backup SRAM and AHB4 in its reach, AN4891 excludes all of D3; the model takes the narrower one, as no example of ST's has buffers there |

A board says so with `out_of_reach`, and `second_port` for a part with two ports.

**Transfers of the H7's MDMA and SPI, and of the newer ADCs.** Each model describes its states at
the top of its file. What is on its way keeps the settings it started with; a register that
firmware writes meanwhile counts from the next buffer, data frame or conversion on.

- MDMA moves one buffer at a time, and chooses the next channel when it is over. A channel that is
  switched off during its buffer finishes it: `EN` reads 1 until then. A request by software
  doesn't write `MDR` to `MAR`. A block that isn't a multiple of its items fails at its last
  buffer, of which nothing is written.
- SPI makes the pauses `MSSI` and `MIDI`. A receiver with `MASRX` stops when its FIFO is full, with
  `SUSP` set, and goes on after `SUSPC`; a chip may already have clocked a few bits more.
- A slave of any SPI takes what it sends out of its data register or FIFO as a data frame begins,
  and `TXE` or an underrun comes then too. What firmware writes later is for the next frame.
- An ADC measures its input at the end of each sampling phase, so an oversampled result is the sum
  of what the input was at each of them. An input that changes between two phases costs one event;
  the phases themselves cost none.
- An ADC whose DMA is in one-shot mode stops its sequence when the DMA has written its last item to
  memory, and `DR` stays. A read of `DR` by firmware, or a bus error of the DMA, doesn't end it.
- Oversampled results are rounded to the nearest. The H7 subtracts an offset (`OFRy`) from the sum,
  before it rounds and shifts; the others have no offsets when they oversample. Without oversampling
  an offset is written as for 12 bits (16 on the H7), whatever the resolution. The watchdogs see the
  H7's whole sum, and the upper 12 of 16 bits on the others; without oversampling they see the sample
  before its offset, and the G4's after it. The H7 keeps eight results if `OVRMOD` is 0, as RM0433's
  chapter 25.4 says; its text on `ISR.OVR` has room for one.
- In discontinuous mode, each trigger or start by software goes on with the next ranks, and a stop
  begins the sequence again. With `TROVS`, each sample needs a trigger. The manuals don't say when
  `ADSTART` clears with a start by software then: here after each sample.

**Triggers between timers, EXTI, ADCs and DACs have edges.** A timer's `TRGO` is a level when it is
`CNT_EN` or an `OCxREF`: its rising and falling edges are told apart, and `EXTEN` and `JEXTEN` choose
among them. DACs, the F1's ADCs and slave timers take rising edges, and a slave's gate is open while
`TRGO` is high. A reset of the timer by RCC lets it fall. Everything else is a pulse with both edges at once: an update, a compare match
(`CCx`), and an EXTI line, of whose pin EXTI has chosen the edge already. The manuals call the
`CCx` inputs of the ADCs events; a chip may need `OCxREF` to change for them.

**A timer's match** has three results. `OCxREF` changes whenever the counter equals `CCRx`. `CCxIF`
is set when `CMS` lets that match through, or at the end of a count that does not reach `CCRx`, where
`OCxREF` stays. DMA requests and `CCx` triggers come with each `CCxIF`, though it is still set.

**The MSI** is as exact as `msi_ppm` says. With `MSIPLLEN` and the LSE it has the
datasheet's multiples of 32768 Hz, so a UART on it is as wrong as on a chip.

**The clock recovery system** (CRS) counts between the LSE's edges, sets its flags and
moves `TRIM`, but the 48 MHz oscillator is exact and stays so whatever `TRIM` says.
Its other source, the start of a USB frame, never comes, as without a cable; Zephyr
chooses that one. The CRS_SYNC pin is `unsupported`.

**Not modelled in these families:** timers on the PLL's clock (F3, G0), comparators,
operational amplifiers, HRTIM, FMAC, CORDIC, AES, USB, UCPD, SAI, SWPMI, DFSDM, LCD and
touch sensing, the F7's and H7's LTDC, DMA2D, JPEG, USB and external memory (the first access
stops the machine; the H7's FMC has registers, as ST's startup code writes one, and stops it when
it is switched on); running code from QUADSPI, the H7's flash CRC unit and swapped banks;
programming the option bytes of the F0, F1, F3 and L0; the second flash bank of an F1 with more
than 512 KB; the voltage detector, as the supply never drops; dual ADC modes; the regulator's
consumption and start-up times other than the oscillators'.

### What isn't modelled

- Which alternate function a pin has: a peripheral works whether or not firmware
  routed it to pins.
- Low power on the F4, F7 and H7: "The families" above.
- Code runs on while the flash it runs from is erased, where a chip stalls. `BSY`
  and the interrupts have the right times.
- CAN errors and arbitration on a plain `[[wire]]`: they need a `[[can]]` bus.
  Host mode of USB OTG, and high speed; Ethernet half duplex and pause frames; dual and triple ADC modes; I2S,
  smartcard, IrDA and synchronous serial modes.

### Real drivers

[`tests/target/drivers/run_suites.py`](../tests/target/drivers/run_suites.py)
builds and runs other people's firmware for these boards, unmodified: Zephyr's
driver tests with its own STM32 drivers, and the examples of ST's STM32Cube packages
for the F4, F1, G0 and L4 with the HAL and LL drivers. The wires a test asks for are in
[`zephyr.toml`](../tests/target/drivers/zephyr.toml) and
[`cube.toml`](../tests/target/drivers/cube.toml).

**ST's examples** (STM32CubeF4, HAL and LL): all 133 of those listed pass, 68 on
the Nucleo F411RE, 34 on the F429ZI, 24 on the Discovery and 7 on the F401RE.
They cover ADC, CRC, DAC, DMA, EXTI, flash, GPIO, I2C, the watchdogs, power, RCC,
RNG, RTC, SPI, timers and UARTs. An example passes when its LED, output or pins say
what its readme promises, so this checks what the example checks; the runner refuses one
that says neither. Left out are
standby mode (3), synchronous USART (2) and DMA2D (2), which aren't modelled, two SPI
examples made of a project for each board, one for an add-on board, and 12 that are
listed for another of these boards.

**ST's examples for the other families** pass too, all of those listed:

| Board | Listed, of the package's | Left out |
|---|---|---|
| Nucleo F103RB (STM32CubeF1) | 87 of 98 | Synchronous USART, dual ADC, option bytes; two RTC examples that report an error on any chip, as they compare `RTC_ERROR_NONE` (1) with `SUCCESS` (0); one that prints through a debugger |
| Nucleo G071RB (STM32CubeG0) | 106 of 154 | Comparators, synchronous USART, the voltage detector; examples made of a project for each board; those that show nothing without a debugger |
| Nucleo L476RG (STM32CubeL4) | 142 of 175 | Comparators, operational amplifiers, SWPMI, the firewall, synchronous USART, dual ADC, option bytes; two that a debugger must start in SRAM; those that show nothing without a debugger |

They include stop, standby and shutdown mode and what wakes a chip from them: a pin, the
RTC, LPTIM, a UART, an LPUART and an I2C address. ST's `HAL_TimeBase_TIM` runs the F103 at
128 MHz, of which costar warns.

Of STM32CubeF7's examples 102 pass on the Nucleo F767ZI, and of STM32CubeH7's 36 on the
Nucleo H743ZI, which has fewer: all that are listed. Two for the F767 aren't, as they print
through a debugger and stop without one. Those for two boards run on two (`--peer`), and
the H7's SPI example at its 25 MHz needs its wires carried more often than every microsecond
(`--wires`).

**Zephyr's driver tests** (v4.5.0) all pass but for one case:

| Driver | Suites, with the boards | Passed |
|---|---|---|
| UART | `uart_basic_api`, `uart_async_api`, `uart_elementary` (Discovery), `uart_async_api` (F429ZI) | 30 |
| GPIO, EXTI | `gpio_basic_api`, `gpio_api_1pin` (Discovery) | 28 |
| DMA | `chan_blen_transfer` (Discovery, F429ZI), `loop_transfer` (Discovery) | 10 |
| SPI | `spi_loopback` (Discovery, F411RE; F429ZI with interrupts), `spi_controller_peripheral` (F429ZI) | 87 |
| I2C | `i2c_target_api`, both ends on one chip (F429ZI, F401RE) | 2 |
| Counters | `counter_basic_api` (Discovery, F429ZI) | 24 |
| CAN | `can/api` (Discovery, F446RE), `can/timing` (Discovery) | 107 |
| ADC, DAC | `adc_api` (Discovery; F401RE with DMA), `adc_stm32_vref`, `dac_api`, `dac_loopback` (F429ZI) | 19 |
| Flash | `flash/common` (Discovery), write protection (F429ZI) | 9 |
| Watchdogs | independent (Discovery), window (F401RE) | 2 |
| RTC, RNG, others | `rtc_api` (F429ZI, F401RE), entropy (Discovery, F429ZI), `hwinfo`, `pwm_loopback` capture (Discovery) | 19 |
| SD card | `disk_access` (Discovery) | 2 of 3 |

- `disk_access`'s erase test must fail: the driver gives `HAL_SD_Erase()` the block
  after the last one to erase, which a card refuses at its end. The runner fails if
  it does anything else.
- `gpio_get_direction` isn't listed, as it skips every case: the driver can't tell.
- The boards' overlays in Zephyr's `adc_api` need two corrections, which
  `zephyr.toml` explains.

**Zephyr on the other families** (v4.5.0): 176 suites on the twelve boards, all of which
pass: `zephyr.toml` lists them, with the wires and the few settings they need. Every board
runs `hello_world`.

| Suite | Boards | Passed |
|---|---|---|
| `kernel/common` | All but the Blue Pill, where it doesn't fit | 788 |
| `kernel/sched/schedule_api` | All but the F072RB, where it doesn't fit | 273 |
| `kernel/timer/timer_api`, `arch/common/interrupt`, `uart_basic_api` | All | 384 |
| `uart_async_api`, `uart_elementary` | F103RB, F091RC, G071RB, G474RE, WB55RG; G071RB, G474RE | 56 |
| `gpio_basic_api` | F072RB, F091RC, F103RB, F303RE, G071RB, G0B1RE, G474RE, L073RZ, L476RG | 63 |
| `chan_blen_transfer`, `loop_transfer` | F091RC, F103RB, G071RB, G0B1RE, G474RE, L476RG, WB55RG; the last four | 36 |
| `spi_loopback`, `spi_controller_peripheral` | F091RC, G071RB, G0B1RE, G474RE, L476RG, WB55RG; G474RE | 170 |
| `i2c_target_api` | F091RC, G071RB, G474RE, L073RZ, L476RG, WB55RG | 6 |
| `counter_basic_api` | F091RC, F103RB, G071RB, G474RE, L073RZ, L476RG, WB55RG | 84 |
| `adc_api`, `dac_api` | All but the F303RE and L432KC; F091RC, G071RB, G474RE, L073RZ | 69 |
| `can/api` | F091RC, F303RE (bxCAN), L432KC | 158 |
| `flash/common` | All but the Blue Pill | 77 |
| Watchdogs, both | F091RC, F103RB, F303RE, G071RB, G474RE, L073RZ, L476RG, WB55RG | 16 |
| `rtc_api` | F091RC, F303RE, G071RB, G474RE, L073RZ, L476RG, WB55RG | 14 |
| Others: entropy, `pwm_loopback` capture, stop mode and its wake-up | L073RZ, L476RG, G474RE, WB55RG; F103RB; F103RB, L476RG, WB55RG | 18 |

The G474RE's `adc_api` samples for longer than its overlay says, as on the Discovery.
costar warns of what the chips would let pass: Zephyr runs the F103's ADC at 36 MHz, where
14 is the limit, and reads the F0's `SYSCFG_CFGR1` with its clock off.

**On the Cortex-M7 boards**, Zephyr's kernel and driver tests pass too, but for the SD card's
same case:

| Tests | F767ZI | H743ZI | Others |
|---|---|---|---|
| Kernel: `common`, scheduling, timers, interrupts, FPU sharing, MPU, caches | 72, 28, 20, 5, 2, 55, 3 | the same | `common` also on the F746ZG and H753ZI |
| `uart_basic_api`, `uart_async_api` | 7, 10 | 7, 10 | |
| `gpio_basic_api` | 7 | 7 | |
| `loop_transfer`, `chan_blen_transfer` | 2, 4 | 4, 8 | |
| `spi_loopback` | 26 | 28 | |
| `i2c_target_api` | | | 1 on the F746ZG and the H753ZI |
| `counter_basic_api` | | 12 | 12 on the F746ZG |
| `can/api`, and with CAN FD | 53 | 67, 67 | |
| `adc_api`, and with DMA | 6 | 7, 7 | with DMA 7 on the F746ZG |
| `flash/common` | 7 | 7 | |
| DAC, entropy, RTC, both watchdogs | 1, 1, 2, 2 | 1, 1, 2, 2 | |
| `pwm_loopback` capture, the clocks | | 9, 4 | |
| `disk_access` | 2 of 3 | 2 of 3 | |
| `echo_client` with `echo_server` on a second board | 1000 TCP packets each over IPv4 and IPv6 | the same | |

A `warning` in each of them is Zephyr's: it runs the F7 at 216 MHz with 5 flash wait states and the
H7's HCLK at 240 MHz with 2, two fewer than the reference manuals ask for.

**Renode 1.17.1** ran the same Discovery images on its `stm32f4_discovery-kit`
platform. The runner gives it no wires, loopbacks or typed text, so the UART,
`spi_loopback`, `gpio_basic_api` and `pwm_loopback` suites can't be compared. Of the
other 13 suites it passes 4:

| Suite | costar | Renode |
|---|---|---|
| `hello_world`, `chan_blen_transfer`, `loop_transfer`, entropy | pass | pass |
| `gpio_api_1pin` | 21 of 21 | 16 of 21 |
| `counter_basic_api` | 12 of 12 | 0 of 12: no alarm |
| `can/api` | 53 of 53 | 3 of 56: the controller doesn't enter init mode |
| `can/timing` | pass | fail, for the same reason |
| `adc_api` | 7 of 7 | no end: `ADC_CR2` isn't implemented |
| `flash/common` | 7 of 7 | 6 of 7 |
| `hwinfo` | 4 of 4 | 3 of 4: reset causes aren't cleared |
| Independent watchdog | pass | no end: the CPU runs from address 0 after the reset |
| `disk_access` | 2 of 3 | no end: `SDIO_STA` isn't implemented |

On the other families, of the suites that need no wires (Renode's `stm32l072`,
`stm32g0`, `stm32f072` and `stm32f103` platforms):

| Board | costar | Renode | What fails there |
|---|---|---|---|
| Nucleo L073RZ | 12 of 12 | 7: hello, the kernel's four, `dac_api`, entropy | `counter_basic_api`; `adc_api` (no end); `rtc_api` (the time doesn't count on); the window watchdog has no model, and after the independent one's reset the CPU runs from address 0 |
| Nucleo G071RB | 12 of 12 | 7: hello, the kernel's four, `chan_blen_transfer`, `dac_api` | The counter and the RTC (PWR isn't modelled), `adc_api` (no end: the calibration), both watchdogs as above |
| Nucleo F072RB | 5 of 5 | 0 | PWR isn't modelled, and Zephyr waits for `DBP` at boot |
| Nucleo F103RB | 11 of 11 | 0 | The LSI never gets ready, and Zephyr waits for it at boot |

On the Cortex-M7 boards (its `nucleo_f767zi` and `nucleo_h753zi` platforms), again of the
suites that need no wires:

| Board | costar | Renode | What fails there |
|---|---|---|---|
| Nucleo F767ZI | 18 of 18 | 13: hello, `kernel/common`, timers, interrupts, FPU sharing, MPU, caches, `adc_api`, `dac_api`, both DMA suites, entropy, `rtc_api` | `can/api` (3 of 56 cases); `flash/common` (all 9: its test area is less than two sectors); neither watchdog has a model |
| Nucleo H743ZI | 20 of 20 | 13: hello, the kernel's six as above, `can/api`, `dac_api`, `flash/common`, the clocks, entropy, `rtc_api` | `loop_transfer` (says nothing), `chan_blen_transfer` (all 8), `counter_basic_api` (4 cases, then no end), `adc_api` (an exception in Renode); the window watchdog has no model, and after the independent one's reset the CPU runs from address 0 |

- `kernel/sched/schedule_api` is counted as not passed on both: it was stopped after 280
  seconds of real time with 18 and 20 cases passed and none failed.
- As they are, Zephyr's H743 images end at boot on Renode, where they wait for the backup
  regulator, which its PWR lacks. For this table they were built without the backup SRAM.

These are Renode's models as they come.

**USB.** [`test_usb_firmware.py`](../python/tests/test_usb_firmware.py) plugs boards with
other people's firmware into costar's host. `COSTAR_USB_FIRMWARE` is a directory
with the ELF files; a test whose file isn't there is skipped. They are:

| Files | Built from |
|---|---|
| `cdc-disco`, `mouse-disco`, `console-disco`, `testusb-disco` | Zephyr's `samples/subsys/usb/{cdc_acm,hid-mouse,console,testusb}` for `stm32f4_disco`; the same with `-nrf` for `nrf52840dk/nrf52840` |
| `mass-f429`, `mass-nrf` | `mass`, with `EXTRA_DTC_OVERLAY_FILE=ramdisk.overlay` |
| `cdc-dwc2` | `cdc_acm` for `nucleo_f429zi` with `DTC_OVERLAY_FILE=nucleo_f413zh_dwc2.overlay`: Zephyr's driver for Synopsys' core. A second overlay has to give the F429's 4 endpoints (`num-in-eps`, `num-out-eps`, `ghwcfg2 = <0x229ecd20>`, `ghwcfg4 = <0x0ff08030>`) and the FIFO sizes that the binding wants (`g-rx-fifo-size = <128>`, `g-np-tx-fifo-size = <64>`, `g-tx-fifo-size = <16 64 32>`) |
| `tu-cdc_msc-0`, `tu-hid_composite-0`, `tu-webusb_serial-0` | TinyUSB's examples for `stm32f407disco`; `tu-cdc_msc-1` is on OTG HS (`RHPORT_DEVICE=1`) |

## 17. Machines that QEMU emulates

Linux and QNX need a processor with an MMU, which neither images built for the
host nor costar's own cores (§15) have. A machine with a `[machine.qemu]` table
runs in a QEMU process of its own, on Linux hosts (x86_64 and arm64); elsewhere
such a scenario ends with an error that says so. Its devices are costar
devices: they have wires, inputs, bridges, expectations and trace records like
any other machine's, and it works beside machines of the other kinds. Nothing
in costar knows which operating system the guest runs.

`GuestCpu` is a `Cpu` that runs ahead of the world, as a target binary's is. So
the world gives it horizons, routes its frames and orders its trace records as
§8 says, and has no code for guests.

```toml
[[machine]]
name = "linux"
devices = [
  { name = "console", kind = "channel", qemu = "serial", console = true },
  { name = "eth", kind = "channel", qemu = "virtio-net-pci", mac = "52:54:00:12:34:56" },
  { name = "gpio", kind = "registers", qemu = "pl061" },
]
[machine.qemu]
system = "aarch64"                    # runs qemu-system-aarch64, from $COSTAR_QEMU_DIR or $PATH
machine = "virt,gic-version=3"        # -M
cpu = "cortex-a53"                    # optional: -cpu
cpus = 2                              # optional (1): they take turns on one host thread
memory_mb = 256                       # optional (256)
kernel = "Image"                      # optional, as are dtb, initrd, bios (files) and append (text);
                                      #   files are looked for as images are
drives = [{ file = "disk.raw" }]      # optional; format ("raw"), readonly (false),
                                      #   device ("virtio-blk-pci"; "pflash" for a flash bank)
args = ["-device", "pvpanic-pci"]     # optional: more QEMU arguments
binary = "/opt/qemu/bin/qemu-system-aarch64"  # optional: instead of looking for it
ns_per_instruction = 1                # optional (1): a power of 2 up to 1024
quantum_us = 100                      # optional (100): the settling interval, below; not the wires' quantum (§6)
clock_base = "2026-01-01T00:00:00"    # optional: the real-time clock at power-on
seed = 1                              # optional: the guest's random numbers
reply_timeout_s = 60                  # optional: real time QEMU may take for 100 ms of its run
```

A device's `qemu` says how the guest reaches it, as QEMU names it:

| `qemu` | Device |
|---|---|
| `serial` | a channel: the machine's own UARTs, in order. `virt` has two on AArch64 and one on RISC-V. |
| `pci-serial`, `virtserialport` | a channel: more serial ports, on PCI or virtio (the port has the device's name) |
| `virtio-net-pci`, `virtio-net-device` | a channel of Ethernet frames |
| `kvaser_pci`, `ctucan_pci` | a channel of CAN frames, as `costar,can` has them; `ctucan_pci` does CAN FD |
| `pl061` | registers: 0 has the levels of the guest's inputs, 1 those of its outputs. With `bios` or a flash drive, `virt` has this controller only with `acpi=off`. |

`console = true` also logs a serial port's lines (`log` records).

**Not supported.** There's no I2C or SPI: `virt` has no controller for either,
and QEMU's vhost-user devices answer from another process, in real time.
QEMU's monitor and its GDB server don't answer while costar holds the main
loop.

### How time is held

`src/costar/qemu/plugin/costar_qemu_clock.c` is a plugin that QEMU loads. QEMU
runs with `-icount shift=N,sleep=off`: virtual time is the number of
instructions executed, and jumps to the next timer while every CPU waits for an
interrupt.

- **The horizon.** QEMU never executes past its next virtual timer, so a timer
  of the plugin's stops the guest at an exact instruction, and its callback
  waits until costar grants more time. **A guest passes a horizon by less than
  one instruction**: by nothing at 1 ns per instruction. The plugin checks this
  at each stop, and a violation is an error.
- **What reaches it** does so at its exact time: the world's horizons see to
  that. A frame is routed at the time the guest sent it.
- **Settling points.** What finishes on the host (disk requests, QEMU's
  deferred work) would reach the guest whenever the host got to it. So QEMU's
  main loop is stopped while the guest executes, and runs only when every CPU
  has gone idle, and after each `quantum` of execution without that. Frames
  from the guest leave at these points too, and so do its resets. They depend on
  virtual time alone.
- **Idle time** costs nothing. A guest whose CPUs all sleep reports when its
  next timer is due. The world doesn't ask it before that, and QEMU then jumps
  there.

So a run repeats exactly, whatever else the host does and however the run is
sliced, with several CPUs, disks and resets too. Five more things in QEMU
depended on the host's timing, and the plugin's comments say how each is held:
which CPU goes on after another thread interrupted the CPUs' round, RCU's
forced interruptions, the order in which parallel disk requests finish, TLB
sizes that follow the time of day, and the instant of a reset.

What a guest *measures* is not real, though: each instruction takes the same
time, whatever it does. Caches, pipelines and contention between cores aren't
modelled.

**A guest's `quantum`** bounds how late a *busy* guest's output leaves, and its disk
requests finish; an idle guest's leave at once. It also bounds serial input: a
busy guest's UART takes a FIFO's worth of input per quantum, and the rest waits
instead of being lost. A shorter quantum costs speed (below).

**Wires without latency** between a guest and another machine that runs ahead
deliver at the wires' quantum, 1 µs unless the scenario says otherwise (§6).
While both are busy, the guest is then stopped every microsecond: give such
wires their real latency, or raise the scenario's `quantum_us`. Two busy guests
took 2.7 times as long on a wire without latency as on one of 1 ms.

### Alternatives that don't hold

- **QMP `stop` and `cont`, or a watchdog's `pause`:** the stop comes from
  another thread, at an instruction that depends on the host.
- **`-accel qtest`** (`clock_step`): executes no guest code.
- **The plugin API's time control:** in QEMU 10.2, TCG doesn't implement it for
  the virtual clock.
- **Record and replay:** a replay repeats its recording, but two recordings
  differ.
- **The GDB server:** can't stop at a time.

### Its life

- `power` inputs work as for other machines: `off` ends the process, and `on`
  boots the guest from the start. Drives keep what was written to them until
  the end of the run.
- A guest that powers itself off (PSCI, SBI, ACPI) is recorded as `stop`, and
  stays off until a `power` input. One that resets is recorded as `reset` and
  boots again. One that panics, with a `pvpanic` device, is recorded as `panic`.
- A missing QEMU, plugin or file, or arguments QEMU refuses, are errors when the
  world is built. If QEMU crashes later, or doesn't answer in `reply_timeout_s`,
  that is the machine's failure, as when a target binary does what costar can't
  (`World::failures`): the machine is off from then on, the others go on, and
  the run fails with what QEMU said. That shows once the guest next has something
  to do.
- **Nothing is left behind.** The process ends with costar, however costar
  ends. The two share only descriptors: no socket has a name, and writable
  drives are private copies in unnamed files in `$TMPDIR`. The original is
  never changed.
- Sessions seek and clone as with other machines, by running again from the
  start.

### What it needs

QEMU 9.0 or later, built with loadable modules (`--enable-modules`), as Debian,
Ubuntu and Fedora build it: only then does the program export the functions the
plugin calls. The plugin says which is missing. It was tested with 10.2.1. It is
found next to the `costar` program, in `lib/costar` of its installation, or at
`$COSTAR_QEMU_PLUGIN`.

It needs a Linux host. costar hands QEMU the plugin and in-memory files as
descriptors (`LD_PRELOAD`, `/proc/self/fd`, `memfd_create()`), and
`PR_SET_PDEATHSIG` ends a guest with costar. macOS has other ways to do these,
but nobody could try them, so it has the error rather than untested code.
Windows also has no `fork()`.

The plugin calls QEMU's internal functions, so that one file is under QEMU's
licence, GPL-2.0-or-later. costar neither links nor includes it: the two are
separate programs that talk over a socket pair (`protocol.h`).

Releases and the container image have the plugin, with its source and licence
beside it (`share/costar/src`, `share/costar/LICENSES`), but not QEMU: both are for
Ubuntu 24.04, whose own QEMU is too old. A build from source makes the plugin too;
`-DCOSTAR_QEMU_PLUGIN=OFF` leaves it out, for those who want nothing under the GPL.

Repeatability is tested for the devices above and for drives given in `drives`.
`args` can add devices that bring in the host: `-netdev user`, drives on the
network or with `aio=native`, `rng-random` (use `rng-builtin`).

### Speed

Measured with QEMU 10.2.1 on a quiet laptop (Core i7-1065G7):

| Alpine Linux, from power-on until it has powered off | costar | QEMU alone, `-icount` | QEMU alone, no `-icount` |
|---|---|---|---|
| AArch64, 0.73 s of virtual time | 2.1 s | 2.0 s | 1.9 s |
| RV64, 0.55 s of virtual time | 1.5 s | 1.4 s | 1.2 s |

- **A busy guest** executes about 360 million instructions a second in a tight
  loop. At 1 ns per instruction, that takes 2.8 times as long as real time.
- **Starting QEMU** takes 25 to 35 ms, up to a bare-metal guest's first line.
- **Stopping at a horizon** and going on takes about 50 µs for an idle guest. A
  busy one that is stopped every 1 ms of virtual time runs 1.04 times as long
  as one that isn't, every 100 µs 1.2 times, and every 10 µs 1.4 times. Other
  machines' events and short wires between guests cause such stops.
- **The quantum** hardly matters above 100 µs. The AArch64 boot takes 2.6 s with
  10 µs, 2.1 s with 100 µs and 2.0 s with 1 ms. In exchange, a busy guest's
  frames leave up to that much later. The quantum is part of the scenario:
  changing it changes the trace.
- **`ns_per_instruction`** is what to raise when a run is too slow. At 4, the
  guest has a quarter of the instructions to execute in the same virtual time.

### Tests

- `tests/qemu/qemu_test.cpp` checks all this with `standin.S`, a bare-metal
  AArch64 guest that boots as a QNX image does, also beside a FreeRTOS image and
  a target binary. It needs clang.
- `qemu_linux_aarch64` and `qemu_linux_riscv64` boot Alpine Linux beside a
  FreeRTOS machine, five times each: once alone, then four at once beside a
  busy process per CPU. All traces must be the same. They need the images:
  `tests/qemu/fetch_images.sh DIR`, then `-DCOSTAR_QEMU_IMAGES=DIR`.
- Without QEMU, or with one older than 9.0, they are all skipped, and say so. CI
  has a job with a newer one.
- **No QNX image has been run.** [QNX.md](QNX.md) says what to expect.

## 18. Nordic boards

`nrf52840dk` and `nrf52dk` are Nordic's nRF52840 and nRF52832 development kits. The
models are in `src/costar/target/nrf/`, from the chips' product specifications.
What §16 says about board files, mistakes, time and the outside holds here too.

- **Bluetooth address.** By default each machine gets its own factory identity.
  For a test that expects a particular peer, set `device_address = 0xC000AABBCCDD`
  under `[peripheral.ficr]` on that peer's board. This sets the two `DEVICEADDR`
  words without changing the chip's other identity registers.
- **Tasks, events and shortcuts** are common to all of these peripherals, so
  `Model` has them: a model says what a task does, and calls `event()`. An event
  first starts the tasks that its shortcuts and PPI name, at the same instant and in
  the order of the board file, then raises the interrupt.
- **Peripherals that share an address** (SPIM0, SPIS0, TWIM0, TWIS0, SPI0 and TWI0)
  are one model whose ENABLE register says which it is. So one part drives each
  interrupt line, as on the chip.
- **The radio** sends and receives the packets of §6 with the times of the product
  specification: ramp-up, `TIFS`, the delay between the air and each event, coding
  and its tails. Whitening, the CRC, address and device address matching, the bit
  counter, RSSI, energy detection and clear channel assessment are what the
  registers ask for. What isn't there stops the machine: direction finding and
  the 802.15.4 header match. To test a driver's turnaround timing, a board can
  set `rxidle_tx_ramp_ns` under `[peripheral.radio]`. This sets the delay from
  TXEN to TXREADY only in IEEE 802.15.4 mode with fast ramp-up when the receiver
  is already in RXIDLE. It defaults to 40,100 ns. Starting from DISABLED and
  the interframe spacing set by TIFS are unchanged.

| Part | Device |
|---|---|
| UART, UARTE | Channel, as for the STM32 |
| SPI, SPIM, SPIS; TWI, TWIM, TWIS | A channel for each bus, `spi<n>` and `i2c<n>`. A chip select is a GPIO pin, which the board file names (`cs`). Turned off or reset on an I2C bus, they let go of it as an STM32's does. |
| RADIO | Channel `radio` (§6) |
| GPIO | Registers: 0 the inputs, 1 the outputs, 16 to 47 one pin each |
| USBD | Channel; a cable's end for `[[usb]]` (§6). Full speed, with EasyDMA one transfer at a time as on the chip. Set Address is answered by itself. VBUS shows in the POWER peripheral. |
| SAADC, COMP | Registers: an input each, in millivolts |
| PWM | Registers: period, pulse and polarity of each output |
| TEMP | Register 0: a quarter of a degree each |
| QSPI | None: its flash chip is part of it |

NFC, I2S, PDM, QDEC, MWU and the CryptoCell aren't modelled: the first access stops the
machine. The debugger's `APPROTECT` has no effect. The low frequency clock is exact
whatever its source, so nothing drifts between two boards.

**Loops that count cycles** end early. costar runs an instruction per cycle, and the
delay loop of Nordic's nrfx, which is also Zephyr's `k_busy_wait()` here, takes 3
cycles for its 2 instructions on the chip. So such a wait is two thirds as long as
it should be. Timers aren't affected. Firmware that compares the two needs a slower
core, in its board file:

```toml
[core]
hz = 42_666_667
```

### Checks

`boards_devicetree_test.py` compares both boards with Zephyr's devicetrees, and
`svd.py` the nRF52840's registers with Nordic's SVD file. The nRF52832 has no SVD
check. `costar_target_tests` tests each model with small programs, and the radio
between two boards: loss, corruption, collisions, and transmissions cut short.

**Zephyr's driver tests** (v4.5.0), with its nRF drivers and Nordic's nrfx, are in the
same [`zephyr.toml`](../tests/target/drivers/zephyr.toml) as the STM32's. All of these
pass, on the nRF52840 DK:

| Driver | Suites | Passed |
|---|---|---|
| UART | `uart_basic_api`, `uart_async_api`, `uart_mix_fifo_poll`, `uart_pm` | 21 |
| GPIO, GPIOTE | `gpio_basic_api` (also with edges found by SENSE), `gpio_api_1pin`, `gpio_hogs` | 48 |
| SPI | `spi_loopback`, `spi_controller_peripheral`, `spi_error_cases` | 42 |
| I2C | `i2c_target_api`, both ends on one chip | 1 |
| TIMER, RTC | `counter_basic_api`, its top value test, the system timer's `nrf_rtc_timer` | 25 |
| ADC | `adc_api`, `adc_error_cases` | 14 |
| PWM | `pwm_api`, `pwm_gpio_loopback` | 5 |
| Flash | `flash/common`, on the chip and on QSPI | 12 |
| Watchdog | `wdt_basic_api`, and with a counter | 2 |
| RNG, ECB, FICR and reset causes | entropy, `crypto_ecb`, `hwinfo` | 6 |

`counter_basic_api` and `nrf_rtc_timer` compare `k_busy_wait()` with a timer, so they
run with the slower core above.

**Radio.** [`tests/target/radio/run_radio.py`](../tests/target/radio/run_radio.py)
builds firmware of Zephyr's, with its own Bluetooth controller and host or its
802.15.4 stack, and runs it on two boards. Every run is done five times, and the
traces must be the same.

| Run | Shows | Packets |
|---|---|---|
| `ble_heart_rate` | `peripheral_hr` advertises; `central_hr` scans, connects, finds the service, subscribes and is notified | 204 in 5 s |
| the same, 10 % lost and 10 % corrupted | the link layer sends again: no notification after the subscription is missing | 452 in 10 s |
| the same, out of reach after 3 s | both ends time out and disconnect | 357 in 9 s |
| `ble_gatt_read` | Zephyr's Bluetooth shell connects by typed commands, reads a characteristic, subscribes and is notified | 415 |
| `ieee802154_echo` | echo client and server over IPv6 and 6LoWPAN, and 5 of 5 pings answered | 267 in 5 s |
| the same, 20 % lost | what is lost stays lost, as that driver doesn't send again: 4 of 5 pings | 52 in 5 s |
| `riot_ping` | RIOT's stack and radio driver (§19): 5 of 5 pings answered | 21 |

OpenThread hasn't been tried.

**A Zephyr image built for the host** can join too. The radio driver needs the chip, so
the image has only Zephyr's Bluetooth host, and talks HCI over a UART
(`zephyr,bt-hci-uart` on a `costar,uart`) to a board that runs Zephyr's `hci_uart`
sample, the controller. That is how such products are built, and costar has no
code for it. In `ble_host_over_hci`, `peripheral_hr` runs so and a third board's
`central_hr` subscribes to it: 242 packets, the same in five runs. Both sides need
`CONFIG_BT_WAIT_NOP=y`, so that the host waits until the controller has started.

**Renode 1.17.1** ran the same images on its `nrf52840` platform. It connects the
heart rate pair too, with as many notifications. Its radio has no clear channel
assessment, so the 802.15.4 pair says nothing after its banner. Of the driver
tests that need no wires:

| Suite | costar | Renode |
|---|---|---|
| `hello_world`, `gpio_hogs`, `spi_error_cases`, `adc_error_cases`, entropy | pass | pass |
| `gpio_api_1pin` | 28 of 28 | 16 of 28, 1 skipped |
| `counter_basic_api` | 12 of 12 | 1 of 12 |
| `counter_basic_api`, top value | 2 of 2 | 1 of 2 |
| `nrf_rtc_timer` | 11 of 11 | 7 of 11 |
| `adc_api` | 7 of 7 | 0 of 7 |
| `flash/common` on the chip | 6 of 9, 3 skipped | stops at a fatal error |
| `flash/common` on QSPI | 6 of 9, 3 skipped | 0 of 9 |
| `crypto_ecb` | pass | fails: "only supports 128-bit AES ECB" |
| `hwinfo` | 4 of 4 | 3 of 4 |
| Watchdog | pass | no reset within 100 s of real time |
| `pwm_api` | 3 of 3 | no end within 100 s of real time |

## 19. Other operating systems

A target binary is only a processor and its devices to costar, so any system that
has a port for a board runs on it. To check that,
[`tests/target/os/run_systems.py`](../tests/target/os/run_systems.py) fetches the
sources of these at the commits that
[`systems.toml`](../tests/target/os/systems.toml) pins, builds them unmodified, and
runs each image several times. It must say what the recipe expects, and the same
at the same instruction every time.

```
run_systems.py build/tests/target/costar_run_board WORK [NAME...]
```

| System | Board | Built from | Checked over the UART |
|---|---|---|---|
| NuttX 13.1.1 | STM32F4 Discovery | its `nsh` configuration | shell: `uname`, `hello`, `sleep` |
| NuttX 13.1.1 | nRF52840 DK | its `nsh` configuration | shell: `uname`, `sleep` |
| RT-Thread 5.3.0 | STM32F4 Discovery | its board support package | shell: `version`, `ps`, `free` |
| RIOT 2026.10 | nRF52840 DK | its `gnrc_networking` example | shell: `ps`, `ifconfig` with the radio, `ping ::1`; two boards ping each other (§18) |
| ThreadX 6.5.2 | STM32F4 Discovery | its Cortex-M4 port, and [an application](../tests/target/os/threadx_stm32f407.c) of ours | threads, a queue, an inherited mutex, time slices, a timer |
| CMSIS-RTX 5.9.1 | nRF52840 DK | its Cortex-M4F port, nrfx, and [an application](../tests/target/os/rtx5_nrf52840.c) of ours | threads, a message queue, an inherited mutex, a timer, event flags |
| none (libopencm3 0.8.0) | STM32F4 Discovery | its USART example with interrupts | sends back what is typed, and an LED toggles |
| Embassy (Rust) | nRF52840 DK | its `uart` example | sends back what is typed |

Mynewt, Arduino and RTIC haven't been tried. None of these systems has a RISC-V
image here: the RISC-V boards are tested with FreeRTOS (§15).

## 20. The Raspberry Pi Pico

`rpi_pico` is Raspberry Pi's board with an RP2040: two Cortex-M0+ (§15), 264 KB of RAM
and 2 MB of flash outside the chip. The models are in `src/costar/target/rp2040/`, from
the RP2040 datasheet. What §16 says about board files, mistakes, time and the outside
holds here too. ELF files as the Pico SDK or Zephyr makes them for flash run as they are.

- **The ROM is costar's own** (`rom/`), written from the datasheet; Raspberry Pi's isn't
  in this repository. It starts as the chip does: core 1 waits for its vector table,
  stack and entry point through the FIFO, while core 0 reads the second stage from
  the flash, checks its CRC, and runs it. A second stage that is wrong stops the machine
  with a message, as the chip would go to USB boot. The table at 0x14 has the
  functions that firmware looks up: bits, memory, flash. The floating-point functions
  are computed by the host (`rom.cpp`), so they take about 25 cycles instead of 70 to
  700. Arithmetic and conversions are exact; sine and the like are correct to a few units in the
  last place, but not bit for bit what the chip's ROM returns.
- **The flash is a SPI NOR part** behind the SSI. The second stage, the ROM's
  functions and firmware's own commands reach it by its commands: read, program, erase,
  status, JEDEC and unique ID. It takes the time a real part does. Code can still run
  from flash meanwhile, where a chip would read garbage.
- **PIO programs are executed**, each instruction in its cycle of the system clock.
  The block runs ahead by itself until something shows: a pin, an interrupt, a request
  for data. If something from outside comes first, it goes on from there. So a slow
  program costs little, and one that changes a pin every few cycles costs an event
  for each change. As on the chip, a pin passes a register on its way out and another on its
  way in, so a program sees its own output two cycles later, or four through the
  synchroniser.
- **DMA moves one item in a cycle** of the system clock, and whoever looks at its registers
  or at memory in between, or stops it, finds it as far as that. Items of the cycles
  up to the next instant at which a core executes something or another event comes are
  moved at once, as if one after the other, as long as both addresses of each are plain memory
  that no core is ahead with. An item that reads or writes a register always goes in its own
  cycle. So a copy costs little while the cores sleep, or while one of them sleeps and the
  other polls `BUSY`, `INTR` or the last word until it is over. Else it is an event for each
  item.
- **Pins.** SIO, PIO and PWM drive them, with pulls, overrides and the outside, and PIO
  programs see each other's pins, and those that a wire on the board joins
  (`jumpers = "2:3 4:5"`). UART, SPI and I2C don't: they are on their own channels, as
  the table says, whatever pins firmware gave them. On a `[[gpio]]` wire a pin of PWM
  looks undriven too. A wire that `resets` the Pico is its RUN pin: it holds both cores.
  INTR has PWM's edges on pins with an interrupt enabled, and on the others from the time
  when firmware first reads it.
- **PWM's counters** cost nothing while nobody waits for a wrap or an edge (as a pad with both
  pulls does, which keeps its last level): what firmware or PIO reads of them then is worked
  out from the time. That shows nowhere. A fractional
  divider counts in whole cycles of the system clock, as PIO's does: a count that falls due within
  a cycle comes in that cycle, for the counter, the pins, the interrupt and DMA alike. A wrap that
  passed before a DMA channel began to wait asks for nothing, though INTR has it.
- **A snapshot** has the registers of each part. What a part works out from another's, as the
  bank does from the pads, it does again once all are there (`Peripheral::restored()`),
  and tells nobody.
- **The quantum** is 1 us. `quantum_ns = 1` in a board file keeps the cores in exact order.
  Both cores' SIO, their FIFOs and spinlocks, are always in exact order.

| Part | Device |
|---|---|
| UART | Channel, as for the STM32 |
| SPI, I2C | Channel, as for the STM32, as master and as slave. A chip select is a GPIO pin which the board file names: `cs = "17"` |
| GPIO | Registers: 0 the inputs, 1 the outputs, 16 to 45 one pin each (2: released) |
| PWM | Registers: period, pulse and polarity of each output, 2n for slice n's A and 2n+1 for its B |
| ADC | Registers: an input each, in millivolts; 4 is the temperature sensor |

**What isn't modelled.** USB: firmware that turns it on stops the machine, so build with the console
on the UART (`pico_enable_stdio_usb` off, the SDK's default). An image for RAM only
(`no_flash`) can't be started. Also refused: interrupts as NMI, IrDA, Microwire, clocks
from pins, PIO's `OUT_STICKY`. Without effect: the flash cache and its counters, the
bus priorities, drive strengths, clock outputs on pins, and sleeping clocks.
`DORMANT` stops the machine. A watchdog can reset the whole chip, with or without
its oscillators, or a core, or what RESETS names; another choice in `PSM.WDSEL` is refused.

Firmware can use `PSM.FRCE_OFF` to reset SIO, PROC0 or PROC1. A reset propagates
through those stages in that order until it meets a stage kept on by
`PSM.FRCE_ON`. For example, forcing PROC0 on lets firmware reset SIO and PROC1
while core 0 continues to run. Resetting SIO releases the spinlocks and clears
the FIFOs. Forcing earlier stages off stops the machine.

**Two boards on one bus.** UART, SPI and I2C pass whole items, not levels, between a Pico and
whatever is at the other end: another Pico, or a board with another chip. What follows from that:
- *Settings of the two ends* aren't compared: a baud rate, parity or number of bits that differs, or
  SPI's clock polarity and phase. The bytes arrive as they were sent. Only a SPI data frame that
  isn't a whole number of the slave's stops the machine.
- *A UART's byte* arrives when the Pico's stop bit ends, and the STM32's when its start bit goes out; a
  Pico that receives has it one byte's time later still, as its receiver takes the bytes one after the
  other. So a byte between two Picos comes a byte's time late. CTS always lets a Pico send. With RTS on, what
  arrives while the FIFO is full waits, as the other side would.
- *A break* (`UARTLCR_H.BRK`) is sent once: when it ends, or after 13 bits, the longest that a LIN
  receiver waits for. If the line is low for less than a byte's time, a byte with the fitting
  bits arrives. Bytes in the FIFO wait for its end. An STM32 at the other end takes the line to be
  low for 13 bits from then on, so if the Pico holds it low for more than 35, it has `IDLE` too soon.
- *A SPI slave* has one wire, and answers whatever chip select the master names; its own chip select
  pin has no effect, `SPH` = 0 with chip select held low between data frames included. It isn't told
  its master's clock: the parameter `slave_hz` (1 MHz) says how long it takes for a data frame. With a master that
  sends one data frame at a time (a Pico, an STM32, an FE310) that is only when its firmware has the last one, or
  when another comes, and it goes along with any clock, though a chip can't follow more than `clk_peri` / 12.
  An nRF's SPIM sends all of a transfer at once, and the slave answers after the time of all data frames but the
  last: set `slave_hz` to that master's clock or more, or the answer comes too late. An answer that comes too
  late for its data frame, over a wire that takes too long, stops the machine if a Pico is the master. An
  STM32, nRF or SiFive master loses the answer: it reads 1s and goes on, with a warning in the trace.
  A master that releases its chip select in the middle of a transfer ends it there, with the data frame it is in.
- *An I2C slave* runs the bus at its `slave_hz` (100 kHz), so a faster master is slowed down to that.
  Nobody ever loses an arbitration, and a second master on the bus is refused as long as the first one's request lasts.
  A slave that is turned off or reset in the middle of a request lets go of the bus: the master
  reads 1s, or has its byte refused.
  A master keeps the bus between two bytes until its firmware asks for a stop, also while `IC_ENABLE`
  is 0: the Pico SDK clears and sets that before each call, and goes on with a transaction that the last
  call left open (`nostop`). A reset, of the chip too, or `IC_ENABLE` = 0 in the middle of a byte ends the
  transaction with a stop.

**Times.** An item of UART, SPI or I2C, a conversion of the ADC and a DMA beat that they ask for come at
a whole nanosecond, rounded for each item, and not at a cycle of `clk_sys`. A slice of PWM whose
`CTR` or `DIV` is written starts a new count of its divider there; the chip doesn't say what
it does with the part of a count that has passed.

**What is ready at once.** PLLs lock, resets are done, clocks switch, the frequency
counter has counted and the ADC is ready in the moment that firmware asks for it. On the
chip that takes from a few cycles (a clock's glitch-free switch) to some 100 us (a PLL).
Firmware that waits for the flag works in both; one that forgets to works only here.
With clock resuscitation enabled, a stopped or too slow `clk_sys` switches to
`clk_ref` and raises the resus interrupt if unmasked. The model checks the rates
when they change and switches immediately, without waiting out `TIMEOUT`.
The crystal takes its `STARTUP` time, and SIO's divider is busy for its 8 cycles, but its
result can be read at once.

A machine stops when all its cores have locked up or firmware ends itself: the SDK's
`exit()` runs into a breakpoint, and what the UART hasn't sent by then is lost.

Tested with, on `rpi_pico`:

| What | Result |
|---|---|
| `raspberrypi/pico-examples` 2.2.0 | 43 examples, unmodified: UART, FIFO and its interrupts, spinlocks and other `pico_sync` parts, timers and alarms, RTC, watchdog, DMA (chains, control blocks, sniffer), flash, PIO (9), PWM, ADC, GPIO interrupts, I2C, SPI, and a SPI master and slave on two Picos |
| FreeRTOS V11 from the same repository | one image with SMP on two cores, and one on one core |
| Zephyr v4.5.0 | 24 suites: the kernel's (common, scheduler, semaphore, mutex, timer, interrupts, MPU) and the drivers' (UART, GPIO, SPI by interrupts, DMA and PIO, I2C, DMA, ADC, PWM, counters, flash, watchdog, hardware information, RTC). Two tests of the interrupt-driven SPI driver fail, as it never ends a transfer without data |
| The vendor's SVD file | all registers of the models have the place and reset value it says, but for 8 whose differences `tools/boards/svd.py` explains |

`tests/target/drivers/pico.toml` lists the examples, and `run_suites.py pico` builds and
runs them; CMake does with `-DCOSTAR_PICO_EXAMPLES=DIR -DCOSTAR_PICO_SDK=DIR`.
