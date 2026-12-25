# QNX on costar

costar can run QNX as a machine that QEMU emulates
([ARCHITECTURE.md §17](ARCHITECTURE.md#17-machines-that-qemu-emulates)),
beside FreeRTOS and Zephyr machines.

**This hasn't been tried with QNX.** The QNX SDP needs an account and a licence,
so costar's tests have none of it. They boot a small bare-metal guest the way a
QNX image boots, and Linux with the same devices. The steps below follow QNX's
public documentation.

## 1. Build an image

With the SDP's environment set (`source qnxsdp-env.sh`):

```bash
mkdir qnx && cd qnx
mkqnximage --type=qemu --arch=aarch64le --build
```

[`mkqnximage`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html)
makes an `output` directory. By the report quoted below, it holds `ifs.bin`,
which QEMU boots as `-kernel`, and `disk-qemu.vmdk`, the disk with everything
else. Convert the disk to a raw image, as a VMDK may refer to a second file,
which costar's private copy wouldn't have:

```bash
qemu-img convert -O raw output/disk-qemu.vmdk output/disk.raw
```

## 2. Compare the machine

`mkqnximage --run` starts QEMU with a command line like this one (from
[a user's report](https://forums.openqnx.com/t/topic/47609)):

```
qemu-system-aarch64 -machine virt-4.2 -cpu cortex-a57 -smp 2 -m 1G
  -drive file=output/disk-qemu.vmdk,if=none,id=drv0 -device virtio-blk-device,drive=drv0
  -netdev bridge,... -device virtio-net-device,netdev=net0,mac=52:54:00:b2:be:3c
  -kernel output/ifs.bin -serial mon:stdio
  -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-device,rng=rng0
```

[`examples/qemu/qnx.toml`](../examples/qemu/qnx.toml) has the same machine, with
these differences:

| `mkqnximage` | costar | Why |
|---|---|---|
| `virt-4.2` | `virt,gic-version=2` | Recent QEMUs no longer have `virt-4.2`. It had a GICv2, as `virt` has by default. |
| `rng-random` | `rng-builtin` | The same random numbers on every run. |
| `-netdev bridge` | a costar channel | Wire it to other machines, or bridge it to a TAP interface. |
| one UART | two | The second is for a wire to another machine. |

If your version prints other options, put them in the scenario.

## 3. Run it

```bash
costar run examples/qemu/qnx.toml --images qnx/output --images build/firmware --format console
```

The scenario types a login and commands at fixed times. Watch the console first,
then set the times: `--until-ms` shortens a run. To type yourself, remove the
inputs and use `--console qnx.console`, which runs in real time.

For the second UART, a PL011 at `0x09040000` with interrupt 40, the scenario
starts
[`devc-serpl011`](https://www.qnx.com/developers/docs/BSP8.0/com.qnx.doc.bsp_xilinx.versal.ve2302_8.0/topic/devc-serpl011.html).
The image must contain that driver. If the image's startup program assigns
interrupt numbers of its own, the 40 changes.

## If it doesn't boot

- **Nothing on the console:** run the same QEMU command without costar. If that
  works, compare it with the scenario: `-M`, `-cpu`, `-smp` and the GIC version
  matter most.
- **An image for another board** (a Raspberry Pi BSP, say) needs QEMU's machine
  of that board, if it has one, not `virt`.
- **An error about QEMU's exports or its version:** see
  [what it needs](ARCHITECTURE.md#what-it-needs).
- **It's slow:** at 1 ns per instruction, a busy guest runs slower than real
  time. Try `ns_per_instruction = 4`.

An x86-64 image (`mkqnximage`'s default) should work the same way with
`system = "x86_64"`. No x86 guest has been tried.
