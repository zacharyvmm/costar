#!/usr/bin/env python3
"""tools/boards/from_devicetree.py with devicetrees made here, so without Zephyr.

boards_devicetree_test.py compares the shipped boards with Zephyr's own.
"""

import pathlib
import sys
import tempfile
import unittest
from types import SimpleNamespace

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/boards"))
import from_devicetree  # noqa: E402


def node(compatible, label, address, size, irqs=()):
    return SimpleNamespace(compats=[compatible], labels=[label], regs=[SimpleNamespace(addr=address, size=size)], children={},
                           interrupts=[SimpleNamespace(data={"irq": irq}) for irq in irqs], props={}, path=f"/soc/{label}")


def devicetree(chip, *nodes):
    soc = SimpleNamespace(compats=[f"st,{chip}", f"st,{chip[:7]}"])
    return SimpleNamespace(nodes=list(nodes), label2node={n.labels[0]: n for n in nodes}, get_node=lambda path: soc)


def problems(edt, board):
    return from_devicetree.check(from_devicetree.describe(edt), from_devicetree.chip_name(edt), board)


def wb55():
    """What Zephyr has: the first 808 KiB of the flash, and 192 KiB of SRAM."""
    return devicetree("stm32wb55", node("st,stm32-flash-controller", "flash", 0x5800_4000, 0x400, [4]),
                      node("soc-nv-flash", "flash0", 0x0800_0000, 808 * 1024), node("mmio-sram", "sram0", 0x2000_0000, 192 * 1024))


class Types(unittest.TestCase):
    def test_a_part_that_is_not_modelled_is_not_asked_for(self):
        edt = devicetree("stm32f446", node("st,stm32-qspi", "quadspi", 0xA000_1000, 0x400, [92]))
        self.assertEqual(problems(edt, ROOT / "boards/nucleo_f446re.toml"), [])

    def test_each_chip_has_the_types_that_its_series_has(self):
        for path in sorted((ROOT / "boards/chips").glob("stm32*.toml")):
            part = from_devicetree.load_board(path)["peripheral"].get("quadspi")
            if part:
                with self.subTest(chip=path.stem):
                    edt = devicetree(path.stem[:9], node("st,stm32-qspi", "quadspi", part["base"], 0x400, part.get("irqs", ())))
                    described = from_devicetree.describe(edt)["peripheral"].get("quadspi", {"type": "stm32-not-modelled"})
                    self.assertEqual(described["type"], part["type"])


class RadioMemory(unittest.TestCase):
    def test_the_radio_core_may_have_some_of_it(self):
        self.assertEqual(problems(wb55(), ROOT / "boards/nucleo_wb55rg.toml"), [])

    def test_an_address_or_a_size_that_is_wrong_is_found(self):
        for change, found in (("[memory.flash]\nbase = 0x08001000", "[memory.flash] base"),
                              ("[memory.sram]\nbase = 0x20001000", "[memory.sram] base"),
                              ("[alias.boot]\ntarget = 0x08001000", "[alias.boot] target"),
                              ("[alias.boot]\nbase = 0x1000", "[alias.boot] base"),
                              ("[alias.boot]\nsize = 0x80000", "[alias.boot] size"),
                              ("[peripheral.flash_array]\nbase = 0x08001000", "[peripheral.flash_array] base"),
                              ("[peripheral.flash_array]\nsize = 0x80000", "[peripheral.flash_array] size"),
                              ("[peripheral.flash_array]\nsize = 0x200000", "[peripheral.flash_array] size"),
                              ("[peripheral.flash]\nbase = 0x58005000", "[peripheral.flash] base"),
                              ("[peripheral.flash]\nsize_kb = 512", "[peripheral.flash] size_kb"),
                              ("[peripheral.flash]\nirqs = [5]", "[peripheral.flash] irqs"),
                              ("[memory.sram]\nsize = 0x20000", "[memory.sram] size")):
            with self.subTest(change=change), tempfile.TemporaryDirectory() as directory:
                board = pathlib.Path(directory) / "board.toml"
                board.write_text(f'include = "{(ROOT / "boards/nucleo_wb55rg.toml").as_posix()}"\n\n{change}\n')
                said = problems(wb55(), board)
                self.assertEqual(len(said), 1, said)
                self.assertIn(found, said[0])


class SimilarChips(unittest.TestCase):
    """What is written for a chip that has no file of its own starts from a similar one's."""

    def written(self, edt):
        board, chip = from_devicetree.describe(edt), from_devicetree.chip_name(edt)
        include, exact = from_devicetree.chip_file(edt, board)
        self.assertFalse(exact)
        with tempfile.TemporaryDirectory() as directory:
            made = pathlib.Path(directory) / "board.toml"
            made.write_text(from_devicetree.write(board, include, exact, chip, "a test"))
            return from_devicetree.load_board(made)

    def test_a_smaller_one_loses_ports_and_aliases(self):
        board = self.written(devicetree("stm32g431", node("st,stm32-gpio", "gpioa", 0x4800_0000, 0x400),
                                        node("mmio-sram", "sram0", 0x2000_0000, 32 * 1024)))
        self.assertEqual(board["peripheral"]["pwr"]["wakeup"], "gpioa.0 - - gpioa.2 -")
        self.assertNotIn("gpioe", board["peripheral"])
        self.assertEqual(list(board["alias"]), ["boot"])

    def test_an_l4_with_i2c4_has_the_register_for_its_clock(self):
        for part, expected in (("i2c4", True), ("i2c3", None)):
            with self.subTest(part=part):
                board = self.written(devicetree("stm32l496", node("st,stm32-i2c-v2", part, 0x4000_8400, 0x400, [83, 84])))
                self.assertIs(board["peripheral"]["rcc"].get("ccipr2"), expected)


if __name__ == "__main__":
    unittest.main()
