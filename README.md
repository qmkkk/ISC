# Invariant-Sufficient Checkpointing (ISC)

This repository contains the RTL and verification tools for ISC v2. ISC
stores state sufficient to continue an interrupted arithmetic recurrence.
The implementation covers OpenC910 radix-16 floating-point division and
square root, and a carry-save Montgomery multiplier.

## Source layout

| Path | Contents |
| --- | --- |
| `rtl/c910/` | Checkpoint codec, preemption wrapper, and the OpenC910 radix-16 datapath with state export and restore ports |
| `rtl/mont/` | 256- and 512-bit Montgomery RTL with streaming carry assimilation |
| `scripts/` | RTL simulation, formal checks, CORDIC model, CV32E40P system simulations, and FPGA build runner |
| `fpga/` | Vivado out-of-context implementation flow |

The OpenC910 wrapper supports drain, abort and replay, direct state saving,
and compact checkpoints. The codec provides a parallel product mode and a
folded product mode. The clock-gate model in `rtl/c910/gated_clk_cell.v` is
a pass-through for this integration.

## Core checks

Run these commands with Python 3.10+, a C++ toolchain, Verilator and Yosys
on Linux or WSL. The release checks use Verilator 5.032 and Yosys 0.52.
Use a build path without spaces for the simulator toolchain.

```sh
python3 scripts/c910_codec_v2_formal.py
python3 scripts/build_preemptible_c910_v2.py
python3 scripts/build_montgomery_v2_100mhz.py
python3 scripts/ablation_window_v2.py
python3 scripts/cordic_v2_proof.py
```

The formal script checks 13 DIV and 13 SQRT cuts with a shared symbolic
product, a reduced-width folded-multiplier miter, and two negative controls.
The RTL runs exercise the full datapaths against their reference results.
The CORDIC script is a software model for the exactness-boundary example.

Build outputs and generated JSON results go under `build/`. Set
`ISC_BUILD_DIR` to choose another directory. Under WSL, use a
disk-backed Linux directory with several gigabytes available for the
four-core simulations. A memory-backed `/tmp` can run out of space.

## CV32E40P system checks

The migration and four-core simulations require a separate CV32E40P
checkout and a bare-metal RISC-V GCC toolchain capable of generating
RV32IMC code. The following commands use the OpenHW revision used
to verify this release. Set `RISCV_PREFIX` if the executable names
or installation path differ from the default `riscv32-unknown-elf-` prefix.

```sh
git clone https://github.com/openhwfoundation/cv32e40p.git deps/cv32e40p
git -C deps/cv32e40p checkout --detach fcd59685681bc2b58e5805497b0c59df14eda810
python3 scripts/build_live_hw_sw_migration_soc.py
python3 scripts/build_quad_cv32_cluster_soc.py
```

Set `CV32E40P_DIR` to use an existing checkout. The migration test checks
106 operand and cut cases. The four-core test compares each architecture's
four result digests with the private accelerator baseline for the same
workload.

## FPGA implementation

Use Vivado 2026.1 with Artix-7 support. The script selects the
`xc7a100tcsg324-1` part, with 16.5 ns constraints for OpenC910 and
256-bit Montgomery and 18.0 ns constraints for 512-bit Montgomery.

```sh
python scripts/route_vivado.py --list
python scripts/route_vivado.py c910_v2_6dsp_b64
```

Use `--vivado` or the `VIVADO` environment variable when the executable is
not on the search path. Each invocation creates a fresh output directory
with its implementation checkpoint and reports. These are FPGA
out-of-context results.

## License

[Apache License 2.0](LICENSE). See [NOTICE](NOTICE) for OpenC910 attribution
and the optional CV32E40P dependency.
