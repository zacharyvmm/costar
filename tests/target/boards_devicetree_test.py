#!/usr/bin/env python3
"""The shipped STM32 boards agree with Zephyr's devicetrees.

    boards_devicetree_test.py ZEPHYR_BASE [HAL_STM32]

Makes each board's edt.pickle as a Zephyr build does (the C preprocessor, then
gen_edt.py), and has tools/boards/from_devicetree.py check the board file.
Exits 77 (skipped) without the STM32 HAL module, which has the pin files.
"""

import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
TOOL = ROOT / "tools/boards/from_devicetree.py"
BOARDS = ["stm32f4_disco", "nucleo_f401re", "nucleo_f411re", "nucleo_f429zi", "nucleo_f446re"]


def make_edt(zephyr, hal, board, out):
    source = zephyr / f"boards/st/{board}/{board}.dts"
    includes = [zephyr / d for d in ("include", "include/zephyr", "dts/common", "dts/vendor", "dts/arm", "dts")] + [hal / "dts"]
    preprocess = ["cc", "-E", "-x", "assembler-with-cpp", "-nostdinc", "-undef", "-D__DTS__", "-P"]
    subprocess.run([*preprocess, *(f"-I{d}" for d in includes), "-o", out / "board.dts", source], check=True)
    subprocess.run([sys.executable, zephyr / "scripts/dts/gen_edt.py", "--dts", out / "board.dts", "--dtc-flags", "",
                    "--bindings-dirs", zephyr / "dts/bindings", "--workspace-dir", zephyr.parent,
                    "--dts-out", out / "zephyr.dts", "--edt-pickle-out", out / "edt.pickle"], check=True)
    return out / "edt.pickle"


def main():
    zephyr = pathlib.Path(sys.argv[1])
    hal = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else zephyr.parent / "modules/hal/stm32"
    if not (hal / "dts/st").exists():
        print(f"skipped: no STM32 HAL module at {hal}")
        return 77
    failed = 0
    for board in BOARDS:
        with tempfile.TemporaryDirectory() as directory:
            edt = make_edt(zephyr, hal, board, pathlib.Path(directory))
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
