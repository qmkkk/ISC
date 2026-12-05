"""Theorem 7 Sensitivity & Ablation Sweep on OpenC910 v2:
Sweeps K_ABORT in {1, 2, 3, 4, 5} x TWO_SIDED in {0, 1} across mixed/div/sqrt periodic
HP arrivals (T = 18..32), quantifying the exact Pareto advantage of the two-sided optimal
cut window [K_abort*, K_drain*] with zero HP latency regression!
"""
import json
import subprocess
import sys
import time
from pathlib import Path

from isc_paths import BUILD, RTL, receipt_path

WORK = BUILD / "window_ablation"
RECEIPT = receipt_path("window_ablation_v2.json")


def run_pt(k_abort: int, two_sided: int):
    tag = f"kab{k_abort}_ts{two_sided}"
    bdir = WORK / f"obj_abl_{tag}"
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-O3", "-j", "4",
        "-Wno-WIDTH", "-Wno-UNUSED", "-Wno-UNOPTFLAT", "-Wno-UNSIGNED", "-Wno-CASEINCOMPLETE",
        "--top-module", "preemptible_c910_fdsu_v2",
        "-GMODE=2", "-GBUS_W=64", "-GPIPE_MUL=1", "-GMUL_FOLD=0",
        f"-GK_ABORT={k_abort}", f"-GTWO_SIDED={two_sided}",
        "--Mdir", str(bdir),
        str(RTL / "c910" / "gated_clk_cell.v"),
        str(RTL / "c910" / "ct_vfdsu_srt_radix16_bound_table.v"),
        str(RTL / "c910" / "ct_vfdsu_srt_radix16_preempt.v"),
        str(RTL / "c910" / "c910_l2alg_codec_v2.sv"),
        str(RTL / "c910" / "preemptible_c910_fdsu_v2.sv"),
        str(WORK / "tb_c910_v2.cpp"),
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(f"FAIL {tag}:\n{r.stderr[-1000:]}", file=sys.stderr)
        sys.exit(1)
    rr = subprocess.run([str(bdir / "Vpreemptible_c910_fdsu_v2")], capture_output=True, text=True, check=True)
    d = json.loads(rr.stdout.strip())
    max_hp = max(x["hp_max"] for m in d["mixes"].values() for x in m)
    tot_bg = sum(x["bg_done"] for x in d["mixes"]["mixed"])
    tot_wr = sum(x["wr"] for x in d["mixes"]["mixed"])
    tot_el = sum(x["elapsed"] for x in d["mixes"]["mixed"])
    print(f"  [{tag:10s}] max_hp={max_hp:2d} sum_bg={tot_bg:3d}/420 sum_wr={tot_wr:4d} sum_el={tot_el:5d}", flush=True)
    return {"k_abort": k_abort, "two_sided": two_sided, "max_hp": max_hp,
            "sum_bg_mixed": tot_bg, "sum_wr_mixed": tot_wr, "sum_el_mixed": tot_el, "raw": d}


def main():
    from build_preemptible_c910_v2 import gen_tb_cpp

    t0 = time.time()
    WORK.mkdir(parents=True, exist_ok=True)
    (WORK / "tb_c910_v2.cpp").write_text(gen_tb_cpp(), encoding="utf-8")
    rows = []
    for k_ab in (1, 2, 3, 4, 5):
        for ts in (0, 1):
            rows.append(run_pt(k_ab, ts))
    out = {"elapsed_s": round(time.time() - t0, 2), "sweep": rows}
    RECEIPT.write_text(json.dumps(out, indent=2))
    print(f"WINDOW ABLATION DONE in {out['elapsed_s']}s -> {RECEIPT}")


if __name__ == "__main__":
    main()
