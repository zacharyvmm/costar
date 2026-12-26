#!/usr/bin/env python3
"""Runs riscv-non-isa/riscv-arch-test (framework 3.x) on costar's RISC-V core.

  riscv_arch_test.py --run COSTAR_RUN_ELF --suite CHECKOUT --reference SAIL_RISCV_SIM
                     --cc riscv-none-elf-gcc --out DIR [--shard I/N] [GROUP or GROUP/TEST ...]

Each test leaves a signature in memory; it must equal that of the Sail model,
the specification's executable form, configured with the same extensions.
Exits with 77 (skipped) without the suite, the model or a compiler, 1 if a
signature differs.
"""
import argparse
import concurrent.futures
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys

GROUPS = ["I", "M", "A", "C", "B", "Zicond", "Zifencei", "hints", "F_Zcf", "D_Zcd", "pmp", "privilege", "F", "D"]
CORE = "rv32imafdc_zba_zbb_zbc_zbs_zbkb_zcb_zicond"
SAIL_EXTENSIONS = """M A F D C B U Zicond Zicntr Zicsr Zifencei Zihintntl Zihintpause Zihpm Zmmul Zaamo Zalrsc
                     Zca Zcf Zcd Zcb Zba Zbb Zbs Zbc Zbkb Zicclsm""".split()
# Tests that this framework, compiler and core can't build.
SKIP = {
    "pmp/pmpf_cfg_wr": "needs Zfhmin",
    "pmp/pmpzicbo_prefetch": "needs Zicbop",
    **{f"privilege/{name}": "its source isn't valid assembly" for name in """henvcfg_m henvcfg_read_illegal_u henvcfg_s
        henvcfg_write_illegal_u menvcfg_m menvcfg_read_illegal_s menvcfg_read_illegal_u menvcfg_write_illegal_s
        menvcfg_write_illegal_u senvcfg_m senvcfg_read_illegal_u senvcfg_s senvcfg_write_illegal_u""".split()},
}

LINK = """OUTPUT_ARCH( "riscv" )
ENTRY(rvtest_entry_point)
SECTIONS {
  . = 0x80000000; .text.init : { *(.text.init) }
  . = ALIGN(0x1000); .tohost : { *(.tohost) }
  . = ALIGN(0x1000); .text : { *(.text) }
  . = ALIGN(0x1000); .data : { *(.data) } .data.string : { *(.data.string) } .bss : { *(.bss) }
}
"""
MODEL = """
#define RVMODEL_DATA_SECTION .pushsection .tohost,"aw",@progbits; .align 8; .global tohost; tohost: .dword 0; \\
  .align 8; .global fromhost; fromhost: .dword 0; .popsection;
#define RVMODEL_HALT li x1, 1; 1: sw x1, tohost, t2; j 1b;
#define RVMODEL_BOOT
#define RVMODEL_DATA_BEGIN RVMODEL_DATA_SECTION .align 4; .global begin_signature; begin_signature:
#define RVMODEL_DATA_END .align 4; .global end_signature; end_signature:
#define RVMODEL_IO_INIT
#define RVMODEL_IO_WRITE_STR(_R, _STR)
#define RVMODEL_IO_CHECK()
#define RVMODEL_IO_ASSERT_GPR_EQ(_S, _R, _I)
#define RVMODEL_IO_ASSERT_SFPR_EQ(_F, _R, _I)
#define RVMODEL_IO_ASSERT_DFPR_EQ(_D, _R, _I)
#define RVMODEL_SET_MSW_INT
#define RVMODEL_CLEAR_MSW_INT
#define RVMODEL_CLEAR_MTIMER_INT
#define RVMODEL_CLEAR_MEXT_INT
#define RVMODEL_PMP_GRAIN 0
#define RVMODEL_NUM_PMPS 16
"""


def sail_config(sail):
    text = subprocess.run([sail, "--rv32", "--print-default-config"], capture_output=True, text=True, check=True).stdout
    text = re.sub(r"(^|\s)//.*$", "", text, flags=re.M)
    config = json.loads(re.sub(r",(\s*[}\]])", r"\1", text))
    for name, extension in config["extensions"].items():
        if "supported" in extension:
            extension["supported"] = name in SAIL_EXTENSIONS
        if "mutable_misa" in extension:
            extension["mutable_misa"] = False
    config["extensions"]["V"]["support_level"] = "Disabled"
    config["base"]["mstatus"]["vs_legal_states"] = "ExtContext_Off"
    for extension in ("Smstateen", "Ssstateen"):
        config["extensions"]["Stateen"][extension]["supported"] = False
    config["memory"]["physaddr_bits"] = 32
    config["base"]["hpmevent_width_bits"] = 32
    return config


def case_of(source):
    """The defines of the test's case for a core without supervisor mode, or None."""
    for line in source.read_text().splitlines():
        if line.startswith((" ", "\t", "RVTEST_CASE")) and "RVTEST_CASE(" in line and "I.*S.*" not in line:
            return re.findall(r"def ([A-Za-z_0-9]+)\s*=\s*([A-Za-z0-9_]+)", line)
    return None


def march_of(group):
    extra = {"C": "_zcb_zbb", "Zicond": "_zicond", "pmp": "_zcb_zbb", "privilege": "", "B": "_zba_zbb_zbc_zbs"}.get(group, "")
    base = "rv32imafdc" if group in ("C", "F_Zcf", "D_Zcd", "pmp", "privilege", "hints") else "rv32imafd"
    return f"{base}_zicsr_zifencei{extra}"


def compare(args, group, source):
    name = f"{group}/{source.stem}"
    if name in SKIP:
        return name, None
    case = case_of(source)
    if case is None:
        return name, None
    elf, ours, reference = (args.out / f"{group}-{source.stem}.{kind}" for kind in ("elf", "costar", "sail"))
    build = [args.cc, f"-march={march_of(group)}", "-mabi=ilp32", "-static", "-mcmodel=medany", "-nostdlib",
             "-nostartfiles", "-DXLEN=32", "-DFLEN=" + ("32" if group in ("F", "F_Zcf") else "64"),
             *(f"-D{key}={value}" for key, value in case), f"-I{args.out}", f"-I{args.suite / 'riscv-test-suite/env'}",
             f"-T{args.out / 'link.ld'}", str(source), "-o", str(elf)]
    built = subprocess.run(build, capture_output=True, text=True, env=os.environ | {"TMPDIR": str(args.out)})
    if built.returncode != 0:
        return name, "doesn't build: " + built.stderr.strip()[-300:]
    for signature in (ours, reference):  # one that --keep left would hide a run that ends early
        signature.unlink(missing_ok=True)
    try:
        model = subprocess.run([args.reference, "--config", str(args.out / "sail.json"), "--test-signature", str(reference),
                                "--signature-granularity", "4", "--inst-limit", "20000000", str(elf)],
                               capture_output=True, text=True, timeout=120)
        ran = subprocess.run([args.run, "--board", "bare", "--isa", CORE, "--param", "misaligned=true", "--param",
                              "semihosting=false", "--for-ms", "1000", "--signature", str(ours), str(elf)],
                             capture_output=True, text=True, timeout=120)
        if not reference.exists():
            return name, "the Sail model leaves no signature: " + (model.stdout + model.stderr).strip()[-300:]
        if not ours.exists() or ran.returncode != 0:
            return name, f"status {ran.returncode} {ran.stderr.strip()}"
        expected, actual = reference.read_text().split(), ours.read_text().split()
        wrong = [i for i, (e, a) in enumerate(zip(expected, actual)) if e != a]
        if wrong or len(expected) != len(actual):
            where = ", ".join(f"word {i}: {actual[i]}, not {expected[i]}" for i in wrong[:3])
            return name, f"{len(wrong)} of {len(expected)} words differ (we have {len(actual)}): {where}"
        return name, ""
    finally:
        if not args.keep:
            for file in (elf, ours, reference):
                file.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True)
    parser.add_argument("--suite", type=pathlib.Path, required=True)
    parser.add_argument("--reference", required=True)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--shard", default="0/1", help="run every N-th test, from the I-th")
    parser.add_argument("--jobs", type=int, default=min(3, os.cpu_count() or 1))
    parser.add_argument("--keep", action="store_true", help="keep the ELF files and signatures")
    parser.add_argument("names", nargs="*")
    args = parser.parse_args()
    tests = args.suite / "riscv-test-suite/rv32i_m"
    if not tests.is_dir() or shutil.which(args.cc) is None or shutil.which(args.reference) is None:
        print("skipped: needs a riscv-arch-test checkout (branch old-framework-3.x), sail_riscv_sim and a RISC-V compiler")
        return 77
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "link.ld").write_text(LINK)
    (args.out / "model_test.h").write_text(MODEL)
    (args.out / "sail.json").write_text(json.dumps(sail_config(args.reference), indent=1))
    index, count = map(int, args.shard.split("/"))
    chosen = [(group, source) for group in GROUPS for source in sorted((tests / group / "src").glob("*.S"))
              if not args.names or group in args.names or f"{group}/{source.stem}" in args.names][index::count]
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(lambda test: compare(args, *test), chosen))
    failures = [(name, why) for name, why in results if why]
    skipped = [name for name, why in results if why is None]
    for name, why in failures:
        print(f"FAIL {name}: {why}")
    for name in skipped:
        print(f"skipped {name}: {SKIP.get(name, 'needs supervisor mode')}")
    print(f"{len(results) - len(failures) - len(skipped)} of {len(results) - len(skipped)} passed")
    return 1 if failures or len(results) == len(skipped) else 0


if __name__ == "__main__":
    sys.exit(main())
