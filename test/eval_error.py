"""
Project 3 quantitative evaluation (runs on the bit-exact golden models, which
the cocotb regression proves identical to the RTL).

  python3 eval_error.py            -> prints tables, writes eval_results.json
                                      and eval_error.png (if matplotlib exists)

Workload: dot products of length L = BLOCKS * N with per-block dynamic range.
  BFP      : per-block shared exponent, Q = 8/6/4-bit mantissas, adapt on/off
  Baseline : uniform INT8 fixed point with ONE scale per vector (per-tensor
             calibration to max|x|), 24-bit saturating accumulator
"""
import json
import math
import random
import statistics as st

from bfp_model import BFPModel, Int8Model, Fp8Model, encode_bfp_block, encode_int8_global, fp8_encode

N, MW, ACCW, ACCW_BL = 8, 8, 24, 24     # overwritten per study in main()


def make_vec(rng, blocks, spread):
    v = []
    for _ in range(blocks):
        scale = 2.0 ** rng.uniform(-spread, spread)
        v += [rng.gauss(0, 1) * scale for _ in range(N)]
    return v


def bfp_dot(x, y, mode, adapt):
    m = BFPModel(N=N, MW=MW, ACCW=ACCW, LANES=LANES)
    m.config(adapt, 1)
    cycles = []
    for k in range(0, len(x), N):
        ea, ma = encode_bfp_block(x[k:k + N])
        eb, mb = encode_bfp_block(y[k:k + N])
        m.load('A', ea, ma, mode)
        m.load('B', eb, mb, mode)
        cycles.append(m.execute()[2])
    return m.value(), m.sat_cnt, m.ovf_cnt, m.unf_cnt, cycles


def int8_dot(x, y):
    sx = math.ceil(math.log2(max(abs(v) for v in x) / 127.0))
    sy = math.ceil(math.log2(max(abs(v) for v in y) / 127.0))
    a, b = encode_int8_global(x, sx), encode_int8_global(y, sy)
    m = Int8Model(N, ACCW_BL)
    m.accum = 1
    for k in range(0, len(a), N):
        m.execute(a[k:k + N], b[k:k + N])
    return m.acc * 2.0 ** (sx + sy), m.sat_cnt


def fp8_dot(x, y):
    """FP8 E4M3 baseline: one power-of-two scale per vector maps max|x| to 448."""
    sx = math.ceil(math.log2(max(abs(v) for v in x) / 448.0))
    sy = math.ceil(math.log2(max(abs(v) for v in y) / 448.0))
    a = [fp8_encode(v / 2.0 ** sx) for v in x]
    b = [fp8_encode(v / 2.0 ** sy) for v in y]
    m = Fp8Model(N, 44, LANES)
    m.accum = 1
    cyc = []
    for k in range(0, len(a), N):
        cyc.append(m.execute(a[k:k + N], b[k:k + N])[2])
    return m.value() * 2.0 ** (sx + sy), m.sat_cnt, cyc


def rel(r, e):
    return abs(r - e) / abs(e) if e else abs(r)


def summarize(errs):
    errs = sorted(errs)
    return dict(median=st.median(errs), mean=st.mean(errs),
                p95=errs[int(0.95 * (len(errs) - 1))], max=errs[-1])


def experiment(spread, blocks=4, trials=500, seed=621):
    rng = random.Random(seed)
    cfgs = [("INT8 fixed-point baseline", None, None), ("FP8 E4M3 baseline", "fp8", None)] + \
           [(f"BFP Q={q} adapt={ad}", md, ad) for md, q in ((0, 8), (1, 6), (2, 4)) if q <= MW
            for ad in (1, 0)]
    res = {c[0]: dict(err=[], sat=0, ovf=0, unf=0, cyc=[]) for c in cfgs}
    for _ in range(trials):
        x, y = make_vec(rng, blocks, spread), make_vec(rng, blocks, spread)
        exact = sum(a * b for a, b in zip(x, y))
        for name, md, ad in cfgs:
            if md is None:
                r, sat = int8_dot(x, y)
                res[name]['err'].append(rel(r, exact))
                res[name]['sat'] += sat
                res[name]['cyc'] += [N // LANES + 1] * blocks
            elif md == "fp8":
                r, sat, cyc = fp8_dot(x, y)
                res[name]['err'].append(rel(r, exact))
                res[name]['sat'] += sat
                res[name]['cyc'] += cyc
            else:
                r, sat, ovf, unf, cyc = bfp_dot(x, y, md, ad)
                d = res[name]
                d['err'].append(rel(r, exact))
                d['sat'] += sat
                d['ovf'] += ovf
                d['unf'] += unf
                d['cyc'] += cyc
    out = {}
    for name, d in res.items():
        s = summarize(d['err'])
        s.update(sat=d['sat'], ovf=d['ovf'], unf=d['unf'])
        if d['cyc']:
            s['cyc_mean'] = st.mean(d['cyc'])
            s['mac_per_cycle'] = N / s['cyc_mean']
        out[name] = s
    return out


def overflow_experiment(blocks=100):
    """Long same-sign accumulation of max-magnitude blocks (beyond ACCW range)."""
    md = {8: 0, 6: 1, 4: 2}[MW]
    q = (1 << (MW - 1)) - 1
    blocks = int(1.5 * 2 ** (ACCW - 1) / (N * q * q)) + 1
    a = [127] * N
    out = {}
    exact = blocks * N * q * q * 2.0 ** (2 * (8 - MW))
    for ad in (1, 0):
        m = BFPModel(N=N, MW=MW, ACCW=ACCW, LANES=LANES)
        m.config(ad, 1)
        m.load('A', 0, a, md)
        m.load('B', 0, a, md)
        for _ in range(blocks):
            m.execute()
        out[f"BFP adapt={ad}"] = dict(rel_err=rel(m.value(), exact), sat=m.sat_cnt, ovf=m.ovf_cnt)
    b = Int8Model(N, ACCW_BL)
    b.accum = 1
    nb = int(1.5 * 2 ** (ACCW_BL - 1) / (N * 127 * 127)) + 1
    for _ in range(nb):
        b.execute(a, a)
    out["INT8 baseline"] = dict(rel_err=rel(b.acc, nb * N * 127 * 127), sat=b.sat_cnt, ovf=0)
    xs = [127.0] * N * nb
    r, sat, _ = fp8_dot(xs, xs)
    out["FP8 baseline"] = dict(rel_err=rel(r, nb * N * 127 * 127), sat=sat, ovf=0)
    out["blocks"] = dict(bfp=blocks, int8=nb)
    return out


STUDIES = {
    "tapeout": dict(N=8, MW=8, ACCW=24, ACCW_BL=24, LANES=1,
                    title="Tapeout configuration N=8, MW=8, ACCW=24, LANES=1 (1x2 tile)"),
}


def run_study(key):
    global N, MW, ACCW, ACCW_BL, LANES
    cfg = STUDIES[key]
    N, MW, ACCW, ACCW_BL, LANES = cfg["N"], cfg["MW"], cfg["ACCW"], cfg["ACCW_BL"], cfg["LANES"]
    print(f"\n##### {cfg['title']}")
    results = {}
    blocks = 32 // N
    for spread, label in ((0, "narrow"), (6, "wide (+-6 octaves)"), (10, "very wide (+-10 octaves)")):
        r = experiment(spread, blocks=blocks)
        results[label] = r
        print(f"\n=== {label}: L=32 ({blocks} blocks), 500 trials ===")
        print(f"{'config':28s} {'median':>10s} {'p95':>10s} {'sat':>5s} {'ovf':>5s} {'unf':>5s} {'MAC/cyc':>8s}")
        for name, s_ in r.items():
            print(f"{name:28s} {s_['median']:10.2e} {s_['p95']:10.2e} "
                  f"{s_['sat']:5d} {s_['ovf']:5d} {s_['unf']:5d} {s_.get('mac_per_cycle', float('nan')):8.2f}")
    ov = overflow_experiment()
    results["long accumulation"] = ov
    print(f"\n=== long accumulation beyond the accumulator range {ov['blocks']} ===")
    for k, v in ov.items():
        if k != "blocks":
            print(f"{k:16s} rel_err={v['rel_err']:.3e} sat={v['sat']} ovf={v['ovf']}")
    return results


def plot(all_res):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    res = all_res["tapeout"]
    labels = [l for l in res if l != "long accumulation"]
    names = [n for n in res[labels[0]] if "adapt=0" not in n or "Q=8" in n]
    fig, ax = plt.subplots(figsize=(8, 3.8))
    w = 0.8 / len(names)
    for i, n in enumerate(names):
        ax.bar([j + i * w for j in range(len(labels))], [res[l][n]['median'] for l in labels], w, label=n)
    ax.set_yscale('log')
    ax.set_xticks([j + 0.4 - w / 2 for j in range(len(labels))])
    ax.set_xticklabels(["narrow", "wide (+-6 octaves)", "very wide (+-10 octaves)"])
    ax.set_ylabel("median relative error, L = 32")
    ax.set_title("BFP vs INT8 and FP8 baselines (N = 8)", fontsize=10)
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig("eval_error.png", dpi=160)
    print("wrote eval_error.png")


def main():
    all_res = {k: run_study(k) for k in STUDIES}
    print(f"\nI/O cost: 2*(N+1)+1 host strobes per block; 3 strobes to read a result")
    with open("eval_results.json", "w") as f:
        json.dump(all_res, f, indent=1)
    plot(all_res)


if __name__ == "__main__":
    main()
