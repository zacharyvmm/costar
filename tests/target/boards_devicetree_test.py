#!/usr/bin/env python3
"""The shipped boards agree with Zephyr's devicetrees.

    boards_devicetree_test.py ZEPHYR_BASE [HAL_STM32]

Makes each board's edt.pickle as a Zephyr build does (the C preprocessor, then
gen_edt.py), and has tools/boards/from_devicetree.py check the board file.
The STM32 boards are skipped without the STM32 HAL module, which has the pin files.
"""

import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
TOOL = ROOT / "tools/boards/from_devicetree.py"
BOARDS = {name: f"st/{name}/{name}.dts" for name in ("stm32f4_disco", "nucleo_f401re", "nucleo_f411re", "nucleo_f429zi", "nucleo_f446re")}
NORDIC_BOARDS = {"nrf52840dk": "nordic/nrf52840dk/nrf52840dk_nrf52840.dts", "nrf52dk": "nordic/nrf52dk/nrf52dk_nrf52832.dts"}


def make_edt(zephyr, hal, source, out):
    includes = [zephyr / d for d in ("include", "include/zephyr", "dts/common", "dts/vendor", "dts/arm", "dts")] + [hal / "dts"]
    preprocess = ["cc", "-E", "-x", "assembler-with-cpp", "-nostdinc", "-undef", "-D__DTS__", "-P"]
    subprocess.run([*preprocess, *(f"-I{d}" for d in includes), "-o", out / "board.dts", zephyr / "boards" / source], check=True)
    subprocess.run([sys.executable, zephyr / "scripts/dts/gen_edt.py", "--dts", out / "board.dts", "--dtc-flags", "",
                    "--bindings-dirs", zephyr / "dts/bindings", "--workspace-dir", zephyr.parent,
                    "--dts-out", out / "zephyr.dts", "--edt-pickle-out", out / "edt.pickle"], check=True)
    return out / "edt.pickle"


def main():
    zephyr = pathlib.Path(sys.argv[1])
    hal = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else zephyr.parent / "modules/hal/stm32"
    boards = dict(NORDIC_BOARDS)
    if (hal / "dts/st").exists():
        boards |= BOARDS
    else:
        print(f"without the STM32 boards: no STM32 HAL module at {hal}")
    failed = 0
    for board, source in boards.items():
        with tempfile.TemporaryDirectory() as directory:
            edt = make_edt(zephyr, hal, source, pathlib.Path(directory))
            environment = {"ZEPHYR_BASE": str(zephyr), "PATH": "/usr/bin:/bin"}
            check = [sys.executable, TOOL, edt, "--check", ROOT / f"boards/{board}.toml"]
            failed += subprocess.run(check, env=environment).returncode != 0
            # What it writes must be a board that costar's own reader accepts,
            # and agree with the devicetree too.
            made = pathlib.Path(directory) / f"{board}.toml"
            made.write_text(subprocess.run([sys.executable, TOOL, edt], env=environment, check=True, text=True, capture_output=True).stdout)
            again = subprocess.run([sys.executable, TOOL, edt, "--check", made], env=environment, text=True, capture_output=True)
            if again.returncode != 0:
                print(f"{board}: the generated file disagrees:\n{again.stdout}")
                failed += 1
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
