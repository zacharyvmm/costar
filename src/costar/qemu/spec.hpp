#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "costar/time.hpp"

namespace costar::qemu {

// How a costar device reaches the guest.
struct Attachment {
  enum class Kind {
    Serial,       // the machine's own UARTs, in order (-serial)
    PciSerial,    // a 16550 on PCI
    VirtioSerial, // a virtserialport, named after the device
    Net,          // `model`, a network card
    Can,          // `model`, a CAN controller on PCI
    Gpio          // the machine's own GPIO controller, of type `model`
  };
  std::string device;  // the costar device
  Kind kind;
  std::string model = {};  // QEMU's name for it, where several fit
  std::string mac = {};    // Net; empty: one made from the device's position
};

// Data a guest keeps while its power is off.  A writable drive is a private
// copy of `file`: guests never change the original.
struct Drive {
  std::filesystem::path file;
  std::string format = "raw";
  bool readonly = false;
  std::string device = "virtio-blk-pci";  // with its properties, or "pflash"
};

// A machine that QEMU emulates.
struct Spec {
  std::string system;                      // "aarch64": qemu-system-aarch64
  std::filesystem::path binary = {};       // instead of looking for qemu-system-<system>
  std::string machine;                     // -M
  std::string cpu = {};                    // -cpu
  uint32_t cpus = 1;                       // -smp; they take turns
  uint32_t memory_mb = 256;                // -m
  std::optional<std::filesystem::path> kernel = {}, dtb = {}, initrd = {}, bios = {};
  std::string append = {};                 // the kernel's command line
  std::vector<Drive> drives = {};
  std::vector<std::string> args = {};      // further QEMU arguments, last
  std::string clock_base = "2026-01-01T00:00:00";  // the real-time clock's reading at power-on
  uint32_t seed = 1;                       // the guest's random numbers
  unsigned icount_shift = 0;               // each instruction takes 2^shift ns
  Time quantum = microseconds(100);        // see Board
  std::chrono::seconds patience{60};       // how long QEMU may take to answer, in real time
  std::vector<Attachment> attachments = {};
};

}  // namespace costar::qemu
