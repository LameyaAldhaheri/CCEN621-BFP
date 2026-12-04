# CCEN 621/785 Project 3: Block-Floating-Point Dot-Product Engine (GF180 Tiny Tapeout, 1×2, shuttle TTGF26e)

Built on the official `ttgf-verilog-template`, gf180mcuD, LibreLane. The workflows use the
template's `tt-gds-action@ttgf26c` tag; if the TTGF26e submission page asks for a newer tag
(`ttgf26d` exists, `ttgf26e` did not yet on 4 Dec 2026), change the four `@ttgf26c` in
`.github/workflows/` to it.

```
src/project.v         Tiny Tapeout top (pins, synchronizers, bus turnaround) + build knobs
src/bfp_dot_core.v    BFP engine: quantize -> MAC -> align -> accumulate -> adaptive exponent -> normalize
src/int8_dot_core.v   baseline 1: uniform INT8 fixed point, same protocol (-DBASELINE_INT8)
src/fp8_dot_core.v    baseline 2: FP8 E4M3, exact 44-bit accumulator, same protocol (-DBASELINE_FP8)
src/config.json       LibreLane config (CLOCK_PERIOD 40 ns, PL_TARGET_DENSITY_PCT 70)
test/test.py          12 self-checking cocotb tests through the TT pins (bit- and cycle-exact scoreboard)
test/test_baseline.py INT8 baseline regression      (make -B BASELINE=yes)
test/test_fp8.py      FP8 baseline regression       (make -B BASELINE=fp8)
test/bfp_model.py     bit-exact, cycle-counting golden models (BFP, INT8, FP8)
test/eval_error.py    quantitative evaluation: relative error, saturation, MAC/cycle
scripts/synth_sweep.py  Lab 4 Yosys/GF180 parameter sweep -> docs/synth_sweep.csv
scripts/gl_yosys.sh     pre-hardening gate-level regression on the Yosys GF180 netlist
docs/info.md          datasheet page (protocol, how to test)
docs/results/         logs and evaluation outputs produced before hardening
```

## Before the first push

1. Done: the top module is `tt_um_lameyaaldhaheri_bfp` (GitHub user LameyaAldhaheri) in
   `src/project.v`, `test/tb.v` and `info.yaml`, and the author is set.
2. Create a GitHub repo, push, and enable **Settings → Pages → Source: GitHub Actions**.
   The `gds` workflow then hardens the design, runs precheck and the post-layout
   gate-level test, and publishes a layout viewer. Download the `tt_submission`
   artifact for the reports used in Labs 5–15.

## Local commands

```bash
cd test && pip install -r requirements.txt
make -B                        # 12 tests, default build (N=8, MW=8, ACCW=24, LANES=1)
make -B BASELINE=yes           # INT8 baseline
make -B BASELINE=fp8           # FP8 baseline
make -B SEED=7 COCOTB_TEST_FILTER=test_random_regression
python3 eval_error.py          # error / saturation / MAC-per-cycle tables + eval_error.png
python3 ../scripts/synth_sweep.py <merged_gf180_tt_5v00.lib>
```

Local hardening (WSL2/macOS + Docker): see the lab manual §3 and
https://tinytapeout.com/guides/local-hardening/

```bash
python3 tt/tt_tool.py --pdk gf180mcuD --create-user-config
python3 tt/tt_tool.py --pdk gf180mcuD --harden
python3 tt/tt_tool.py --pdk gf180mcuD --print-warnings
python3 tt/tt_tool.py --pdk gf180mcuD --print-stats     # utilisation / cell counts
```

## Build knobs (src/project.v)

| knob | default | sweep | note |
|---|---|---|---|
| N | 8 | 4 / 8 | vector length |
| MW | 8 | 4 / 6 / 8 | stored mantissa width; runtime mode must satisfy Q ≤ MW |
| ACCW | 24 | 16 / 24 | 2·MW + log2 N must be ≤ ACCW − 1 |
| LANES | 1 | 1 / 2 / N | multipliers instantiated |
| `BASELINE_INT8` | off | define | builds the INT8 baseline (ACCW_BL = 24) |
| `BASELINE_FP8` | off | define | builds the FP8 E4M3 baseline (ACCW_FP8 = 44) |

The full 8-bit engine (N=8, MW=8, ACCW=24, LANES=1) synthesizes to ≈ 69.4 k µm²,
0.62 of the 1×2 tile (346.64 × 325.36 µm = 112 783 µm²). It does not fit 1×1
(1.24×). See `docs/synth_sweep.csv`.
