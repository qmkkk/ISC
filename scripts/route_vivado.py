"""Run the ISC v2 out-of-context FPGA configurations on Artix-7."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from isc_paths import BUILD, ROOT, RTL

C910 = "preemptible_c910_fdsu_v2"
MONT = "preemptible_mont_v2"
C910_SOURCES = [
    RTL / "c910" / name for name in (
        "gated_clk_cell.v", "ct_vfdsu_srt_radix16_bound_table.v",
        "ct_vfdsu_srt_radix16_preempt.v", "c910_l2alg_codec_v2.sv", C910 + ".sv",
    )
]
MONT_SOURCES = [RTL / "mont" / (MONT + ".sv")]


def c910(mode, bus, fold):
    return C910, C910_SOURCES, 16.5, {
        "MODE": mode, "BUS_W": bus, "PIPE_MUL": 1, "MUL_FOLD": fold,
        "K_ABORT": 2, "TWO_SIDED": 1,
    }


def mont(width, mode, abort, drain, two_sided):
    return MONT, MONT_SOURCES, 16.5 if width == 256 else 18.0, {
        "W_BITS": width, "MODE": mode, "K_ABORT": abort,
        "K_DRAIN": drain, "TWO_SIDED": two_sided,
    }


CASES = {
    "c910_v2_l1_b64": c910(1, 64, 0),
    "c910_v2_6dsp_b64": c910(2, 64, 0),
    "c910_v2_2dsp_b64": c910(2, 64, 1),
    "c910_v2_2dsp_b32": c910(2, 32, 1),
    "m256_v2_drain": mont(256, 3, 0, 0, 0),
    "m256_v2_l0": mont(256, 0, 2, 2, 1),
    "m256_v2_l2_2s": mont(256, 1, 2, 2, 1),
    "m512_v2_drain": mont(512, 3, 0, 0, 0),
    "m512_v2_l0": mont(512, 0, 2, 4, 1),
    "m512_v2_l2_2s": mont(512, 1, 2, 4, 1),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", metavar="CASE",
                        help="Run named cases (default: all). Use --list to view names.")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--vivado", default=os.environ.get("VIVADO", "vivado"))
    args = parser.parse_args()
    if args.list:
        print("\n".join(CASES))
        return
    invalid = set(args.cases) - CASES.keys()
    if invalid:
        parser.error(f"unknown cases: {', '.join(sorted(invalid))}")
    tool = shutil.which(args.vivado) or shutil.which(args.vivado + ".bat")
    if tool is None:
        parser.error("Vivado executable not found. Set VIVADO or pass --vivado.")
    tool = str(Path(tool).resolve())
    results = BUILD / "fpga"
    results.mkdir(parents=True, exist_ok=True)
    run_dir = Path(tempfile.mkdtemp(prefix="vivado-", dir=results))
    print(f"Outputs: {run_dir}", flush=True)
    for case in args.cases or CASES:
        top, sources, period, generics = CASES[case]
        work = run_dir / case
        work.mkdir()
        for source in sources:
            shutil.copyfile(source, work / source.name)
        (work / "files.txt").write_text("\n".join(p.name for p in sources) + "\n", encoding="utf-8")
        (work / "generics.txt").write_text("\n".join(f"{k}={v}" for k, v in generics.items()) + "\n",
                                           encoding="utf-8")
        cmd = [tool, "-mode", "batch", "-nojournal", "-nolog",
               "-source", str(ROOT / "fpga/route_ooc.tcl"),
               "-tclargs", work.as_posix(), top, str(period)]
        with (work / "vivado.log").open("w", encoding="utf-8") as log:
            subprocess.run(cmd, check=True, cwd=work, stdout=log, stderr=subprocess.STDOUT)
        slack = {label: float((work / name).read_text().strip())
                 for label, name in (("setup_slack_ns", "internal_timing.txt"),
                                     ("hold_slack_ns", "internal_hold.txt"))}
        (work / "timing.json").write_text(json.dumps({"period_ns": period, **slack}, indent=2) + "\n",
                                          encoding="utf-8")
        print(f"{case}: {slack}", flush=True)


if __name__ == "__main__":
    main()
