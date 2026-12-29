#pragma once

#include <filesystem>
#include <span>
#include <string_view>

#include "costar/target/board.hpp"

namespace costar::target {

// Reads a board file: TOML that says what a BoardSpec holds.
//
//   include = "chips/stm32f407xg.toml"  # or a list; relative to this file
//   name = "stm32f4_disco"              # default: the file's name
//
//   svd = "STM32F407.svd"               # optional, relative to this file: names and reset values of registers
//   unmodelled = "svd"                  # "stop" (default), "warn" or "svd": Unmodelled in board.hpp
//
//   [core]
//   type = "cortex-m4"
//   hz = 16_000_000
//   irq_lines = 82
//   fpu = true                          # what else the core type takes
//
//   [core.m4]                           # instead of [core]: each of several cores
//   held_in_reset = true                # until the chip lets it start
//
//   [memory.sram]
//   base = 0x20000000
//   size = 0x20000
//   writable = true                     # the default; false for flash
//   persistent = false                  # the default
//   erased = 0                          # what read-only memory holds at first (0xFF)
//
//   [alias.boot]                        # shows `size` bytes of `target` at `base`
//   base = 0x0
//   target = 0x08000000
//   size = 0x100000
//
//   [peripheral.usart2]
//   type = "stm32-usart"
//   base = 0x40004400
//   size = 0x400
//   irqs = [38]
//   clock = "apb1:17"                   # what else the peripheral type takes
//
// With several cores, `cores = ["m4"]` says which of them see a memory, an alias
// or a peripheral, and `irq_cores` which get a peripheral's interrupts, if not
// all.  `quantum_ns = 1000`, before the first table, is how far one core may run
// ahead of the others (System).
//   [peripheral.sensor_hub]            # no model: registers that only answer (stub.hpp)
//   type = "stub"
//   base = 0x40020000
//   size = 0x400
//   registers = [
//     { name = "ID", offset = 0x0, value = 0x1234, writable = 0 },   # a constant
//     { name = "CTRL", offset = 0x4 },                               # reads what was written
//     { name = "STATUS", offset = 0x8, set = 0x1, after_reads = 3 }, # bit 0 is 1 from the 4th read on
//     { name = "READY", offset = 0xc, set = 0x80, after_us = 50, after_write = "CTRL" },
//   ]
//
// An included file's entries come first, in the order they are written.  The
// including file adds to them, and changes the keys it gives: a table with only
// `hse_hz = 25_000_000` changes just that.  `remove = true` takes an entry away.
//
// Anything wrong is a std::runtime_error that begins "file:line: ".
BoardSpec load_board(const std::filesystem::path& file);

// The file of the board `name`: `name`.toml, or `name` itself if it ends in
// .toml, in the first of `dirs` that has it, and then among costar's own
// boards: those installed with this program, or those in the source tree it
// was built from.  An absolute path is that file.
std::filesystem::path find_board(std::string_view name, std::span<const std::filesystem::path> dirs);

}  // namespace costar::target
