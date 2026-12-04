#!/usr/bin/env python3
"""
Lab 4 parameter sweep: Yosys + GF180MCU (gf180mcu_fd_sc_mcu7t5v0, tt 25C 5V)
technology mapping of the full Tiny Tapeout top for every feasible
(N, MW, ACCW, LANES) point, plus the INT8 baseline.

usage: python3 scripts/synth_sweep.py <merged_liberty.lib> [out.csv]

Area is pre-placement standard-cell area (no fill/tap/endcap, no CTS or
resizer buffers) - an estimate of A_logic, not a sign-off number.
"""
import csv
import itertools
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TILE_1X1 = 55867.0          # um^2, 347 x 161 (project handout, Section 1)
TILE_1X2 = 112783.0         # um^2, 346.64 x 325.36 (tt-support-tools gf180mcuD tile_sizes.yaml)
CORE_1X1 = None             # fill in from the LibreLane floorplan report (Lab 6)


def feasible(n, mw, accw, lanes, baseline=False):
    nb = max(1, (n - 1).bit_length())
    if baseline == "fp8":
        return n % lanes == 0
    pw = (16 if baseline else 2 * mw) + nb
    return pw <= accw - 1 and n % lanes == 0


def run(lib, n, mw, accw, lanes, baseline=False):
    top = open(os.path.join(ROOT, "src", "project.v")).read()
    for k, v in dict(N=n, MW=mw, ACCW=accw, LANES=lanes).items():
        top = re.sub(rf"(localparam integer {k}\s*=\s*)\d+", rf"\g<1>{v}", top)
    with tempfile.TemporaryDirectory() as td:
        pv = os.path.join(td, "project.v")
        open(pv, "w").write(top)
        defs = {False: "", "int8": "-DBASELINE_INT8 ", "fp8": "-DBASELINE_FP8 "}[baseline]
        ys = f"""
read_verilog -sv {defs}{pv} {ROOT}/src/bfp_dot_core.v {ROOT}/src/int8_dot_core.v {ROOT}/src/fp8_dot_core.v
synth -top tt_um_lameyaaldhaheri_bfp -flatten
dfflibmap -liberty {lib}
abc -liberty {lib}
opt_clean
stat -liberty {lib}
"""
        log = subprocess.run(["yosys", "-p", ys], capture_output=True, text=True,
                             cwd=td).stdout
    area = float(re.findall(r"Chip area for module.*?:\s*([\d.]+)", log)[-1])
    stat = log[log.rfind("Number of cells"):]
    cells = int(re.search(r"Number of cells:\s+(\d+)", stat).group(1))
    ffs = sum(int(c) for c in re.findall(r"__(?:dff|sdff)\w*\s+(\d+)", stat))
    name = {False: "BFP", "int8": "INT8 baseline", "fp8": "FP8 E4M3 baseline"}[baseline]
    return dict(design=name, N=n, MW=8 if baseline else mw,
                ACCW={"fp8": 44, "int8": 24}.get(baseline, accw), LANES=lanes, cells=cells,
                flops=ffs, area_um2=round(area, 1),
                U_1x1=round(area / TILE_1X1, 3), U_1x2=round(area / TILE_1X2, 3),
                fits_1x1=area <= 0.8 * TILE_1X1, fits_1x2=area <= 0.8 * TILE_1X2)


def main():
    lib = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "docs", "synth_sweep.csv")
    pts = []
    for n, mw, accw in itertools.product((4, 8), (4, 6, 8), (16, 24)):
        for lanes in sorted({1, 2, n}):
            if feasible(n, mw, accw, lanes):
                pts.append((n, mw, accw, lanes, False))
            else:
                print(f"reject infeasible N={n} MW={mw} ACCW={accw} LANES={lanes}")
    for n in (4, 8):
        for lanes in sorted({1, n}):
            for kind in ("int8", "fp8"):
                if feasible(n, 8, 24, lanes, kind):
                    pts.append((n, 8, 24, lanes, kind))
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as ex:
        rows = list(ex.map(lambda p: run(lib, *p), pts))
    rows.sort(key=lambda r: (r["design"], r["N"], r["MW"], r["ACCW"], r["LANES"]))
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
