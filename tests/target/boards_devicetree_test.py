#!/usr/bin/env python3
"""The shipped boards agree with Zephyr's devicetrees.

    boards_devicetree_test.py ZEPHYR_BASE [HAL_STM32] [--load COSTAR_DUMP_REGISTERS]

Makes each board's edt.pickle as a Zephyr build does (the C preprocessor, then
gen_edt.py), and has tools/boards/from_devicetree.py check the board file.  Then it has
the tool write board files, also for chips that costar has none for, and with --load
costar makes a machine of each.
The STM32 boards need the STM32 HAL module, which has the pin files.  Without it only
Nordic's are compared, and the exit code is 77: the test is not to look as if it had passed.
"""

import argparse
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
TOOL = ROOT / "tools/boards/from_devicetree.py"
BOARDS = {name: f"st/{name}/{name}.dts" for name in (
    "stm32f4_disco", "nucleo_f401re", "nucleo_f411re", "nucleo_f429zi", "nucleo_f446re", "nucleo_f072rb", "nucleo_f091rc",
    "nucleo_f103rb", "nucleo_f303re", "nucleo_g071rb", "nucleo_g0b1re", "nucleo_g474re", "nucleo_l073rz", "nucleo_l432kc",
    "nucleo_l476rg", "nucleo_wb55rg", "nucleo_f746zg", "nucleo_f767zi", "nucleo_h743zi", "nucleo_h753zi")} | {"stm32_min_dev": "others/stm32_min_dev/stm32_min_dev.dts"}
# Of chips without a file, one a series.
OTHERS = {name: f"st/{name}/{name}.dts" for name in (
    "nucleo_f030r8", "nucleo_f302r8", "nucleo_g031k8", "nucleo_g431rb", "nucleo_l053r8", "nucleo_l452re", "nucleo_l496zg")}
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
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("zephyr", type=pathlib.Path)
    parser.add_argument("hal", type=pathlib.Path, nargs="?")
    parser.add_argument("--load", metavar="COSTAR_DUMP_REGISTERS")
    arguments = parser.parse_args()
    zephyr = arguments.zephyr
    hal = arguments.hal or zephyr.parent / "modules/hal/stm32"
    boards = dict(NORDIC_BOARDS)
    has_stm32 = (hal / "dts/st").exists()
    if has_stm32:
        boards |= BOARDS | OTHERS
    elif arguments.hal:
        sys.exit(f"{hal} is not the STM32 HAL module: it has no dts/st")
    else:
        print(f"without the STM32 boards: no STM32 HAL module at {hal}")
    failed = 0
    for board, source in boards.items():
        with tempfile.TemporaryDirectory() as directory:
            edt = make_edt(zephyr, hal, source, pathlib.Path(directory))
            environment = {"ZEPHYR_BASE": str(zephyr), "PATH": "/usr/bin:/bin"}
            if board not in OTHERS:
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
            if arguments.load and subprocess.run([arguments.load, made], stdout=subprocess.DEVNULL).returncode != 0:
                print(f"{board}: costar doesn't take the generated file")
                failed += 1
    return 1 if failed else 0 if has_stm32 else 77


if __name__ == "__main__":
    sys.exit(main())
