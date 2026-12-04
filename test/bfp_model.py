"""
Bit-exact, cycle-counting golden model of bfp_dot_core.v and int8_dot_core.v
(CCEN 621/785 Project 3).  Used by test.py (scoreboard) and eval_error.py.
"""
import math

EMAX, EMIN = 127, -128
MODE_SHIFT = {0: 0, 1: 2, 2: 4}          # precision mode -> 8 - Q


def fits(x, w):
    return -(1 << (w - 1)) <= x < (1 << (w - 1))


def rne_quant(m, md):
    """Quantize signed 8-bit mantissa m to Q = 8 - shift bits (RNE + saturate)."""
    s = MODE_SHIFT[md]
    if s == 0:
        return m
    sh = m >> s
    g = (m >> (s - 1)) & 1
    st = 1 if (m & ((1 << (s - 1)) - 1)) else 0
    r = sh + (g & (st | (sh & 1)))
    qmax = (1 << (8 - s - 1)) - 1
    return min(r, qmax)


def half_rne(x):
    return (x >> 1) + ((x & 1) & ((x >> 1) & 1))


class BFPModel:
    def __init__(self, N=8, MW=8, ACCW=24, LANES=8, GUARD=2):
        self.N, self.MW, self.ACCW, self.LANES, self.GUARD = N, MW, ACCW, LANES, GUARD
        self.AMAX = (1 << (ACCW - 1)) - 1
        self.AMIN = -(1 << (ACCW - 1))
        self.reset()

    # ------------------------------------------------------------ state
    def reset(self):
        self.adapt, self.accum = 1, 0
        self.qa = [0] * self.N
        self.qb = [0] * self.N
        self.ea = self.eb = 0
        self.a_ok = self.b_ok = 0
        self.clear()

    def clear(self):
        self.acc, self.eacc, self.acc_valid = 0, 0, 0
        self.a_ok = self.b_ok = 0
        self.res_m = self.res_e = 0
        self.ovf_cnt = self.unf_cnt = self.sat_cnt = self.blk_cnt = 0
        self.err = self.sat_st = self.adp_st = 0

    def mode_ok(self, md):
        return md in MODE_SHIFT and (8 - MODE_SHIFT[md]) <= self.MW

    def config(self, adapt, accum):
        self.adapt, self.accum = adapt, accum

    def load(self, which, e, mants, md=0):
        """Model of a well-formed LOAD packet. Returns False if header rejected."""
        if not (-16 <= e <= 15) or not self.mode_ok(md):
            self.err = 1
            if which == 'A':
                self.a_ok = 0
            else:
                self.b_ok = 0
            return False
        q = [rne_quant(m, md) for m in mants]
        eff = e + MODE_SHIFT[md]
        if which == 'A':
            self.qa, self.ea, self.a_ok = q, eff, 1
        else:
            self.qb, self.eb, self.b_ok = q, eff, 1
        return True

    # ------------------------------------------------------------ execute
    def execute(self):
        """Returns (res_m, res_e, busy_cycles)."""
        if not (self.a_ok and self.b_ok):
            self.err = 1
            return None
        A = self.ACCW
        hr = lambda v: -(1 << (A - 2)) <= v < (1 << (A - 2))
        spare = lambda v: -(1 << (A - self.GUARD - 2)) <= v < (1 << (A - self.GUARD - 2))
        fit16 = (lambda v: True) if A == 16 else (lambda v: fits(v, 16))

        cyc = self.N // self.LANES                         # MUL
        p = sum(a * b for a, b in zip(self.qa, self.qb))
        ep = self.ea + self.eb
        g = s = 0
        unf = ovf = sat = ren = 0
        if not self.accum:
            self.acc_valid = 0

        # ALIGN
        first = False
        while True:
            cyc += 1
            if (not self.acc_valid) or self.acc == 0:
                self.acc, self.eacc, self.acc_valid = p, ep, 1
                first = True
                break
            d = ep - self.eacc
            if d == 0:
                p += g & (s | (p & 1))
                unf |= g | s
                g = s = 0
                break
            elif d < 0:
                if d < -25:
                    unf |= g | s | (p != 0)
                    p, g, s, ep = 0, 0, 0, self.eacc
                else:
                    s |= g
                    g = p & 1
                    p >>= 1
                    ep += 1
            else:
                if hr(p):
                    p <<= 1
                    ep -= 1
                elif self.adapt and self.eacc < EMAX:
                    self.acc = half_rne(self.acc)
                    self.eacc += 1
                    ovf = 1
                else:
                    p = self.AMIN if p < 0 else self.AMAX
                    ep = self.eacc
                    sat = 1

        if not first:
            # ADD
            cyc += 1
            sm = self.acc + p
            if fits(sm, A):
                self.acc = sm
            elif self.adapt and self.eacc < EMAX:
                self.acc = half_rne(sm)
                self.eacc += 1
                ovf = 1
            else:
                self.acc = self.AMIN if sm < 0 else self.AMAX
                sat = 1
            # RENORM
            while True:
                cyc += 1
                if (self.adapt and unf and self.acc != 0 and spare(self.acc)
                        and self.eacc > EMIN):
                    self.acc <<= 1
                    self.eacc -= 1
                    ren = 1
                else:
                    break
            p, ep, g, s = self.acc, self.eacc, 0, 0

        # OUT
        while True:
            cyc += 1
            if not fit16(p):
                s |= g
                g = p & 1
                p >>= 1
                ep += 1
            else:
                p += g & (s | (p & 1))
                g = s = 0
                break
        # OUTRND
        while True:
            cyc += 1
            if not fit16(p):
                p >>= 1
                ep += 1
            else:
                break
        out_sat = ep > EMAX
        if p == 0:
            self.res_m, self.res_e = 0, 0
        elif out_sat:
            self.res_m, self.res_e = (-32768 if p < 0 else 32767), 127
        else:
            self.res_m, self.res_e = p, ep
        self.ovf_cnt = min(15, self.ovf_cnt + ovf)
        self.unf_cnt = min(15, self.unf_cnt + unf)
        self.sat_cnt = min(255, self.sat_cnt + (sat | out_sat))
        self.blk_cnt = 0          # block counter removed from RTL (area)
        self.sat_st |= sat | out_sat
        self.adp_st |= ovf | ren
        return self.res_m, self.res_e, cyc

    def value(self):
        return self.res_m * 2.0 ** self.res_e

    def flags(self):
        return (self.accum << 7 | self.adapt << 6 | self.acc_valid << 5 |
                self.adp_st << 4 | self.sat_st << 3 | self.err << 2 |
                self.a_ok << 1 | self.b_ok)


class Int8Model:
    """Controlled baseline: uniform INT8 fixed point, saturating accumulator."""

    def __init__(self, N=8, ACCW=24):
        self.N, self.ACCW = N, ACCW
        self.acc = 0
        self.accum = 0
        self.sat_cnt = 0

    def execute(self, a, b):
        p = sum(x * y for x, y in zip(a, b))
        base = self.acc if self.accum else 0
        sm = base + p
        lim = 1 << (self.ACCW - 1)
        if not fits(sm, self.ACCW):
            sm = lim - 1 if sm > 0 else -lim
            self.sat_cnt += 1
        self.acc = sm
        return sm


# ---------------------------------------------------------------- host side
def encode_bfp_block(x):
    """Real vector -> (shared exponent, int8 mantissas) as a host would send it."""
    mx = max(abs(v) for v in x)
    if mx == 0:
        return 0, [0] * len(x)
    e = math.ceil(math.log2(mx / 127.0))
    e = max(-16, min(15, e))
    mants = [max(-128, min(127, round(v / 2.0 ** e))) for v in x]
    return e, mants


def encode_int8_global(x, scale_exp):
    return [max(-128, min(127, round(v / 2.0 ** scale_exp))) for v in x]


# ---------------------------------------------------------------- FP8 E4M3
def fp8_decode(code):
    """E4M3 byte -> (sign, significand 0..15, effective exponent 1..15, is_nan)."""
    s, e, m = (code >> 7) & 1, (code >> 3) & 0xF, code & 7
    nan = e == 0xF and m == 7
    sig = ((1 if e else 0) << 3) | m
    return s, sig, max(e, 1), nan


def fp8_value(code):
    s, sig, e, nan = fp8_decode(code)
    if nan:
        return float('nan')
    return (-1) ** s * sig * 2.0 ** (e - 7 - 3)


_FP8_TABLE = sorted({fp8_value(c): c for c in range(256)
                     if not math.isnan(fp8_value(c)) and not (c == 0x80)}.items())


def fp8_encode(x):
    """Real -> nearest E4M3 code, ties to even significand, saturate to +-448."""
    best = None
    for v, c in _FP8_TABLE:
        d = abs(v - x)
        if best is None or d < best[0] or (d == best[0] and (c & 1) == 0):
            best = (d, c)
    return best[1]


class Fp8Model:
    """Bit-exact, cycle-counting model of fp8_dot_core.v (Kulisch accumulator)."""

    def __init__(self, N=8, ACCW=44, LANES=1):
        self.N, self.ACCW, self.LANES = N, ACCW, LANES
        self.accum = 0
        self.clear()

    def clear(self):
        self.acc = 0
        self.res_m = self.res_e = 0
        self.sat_cnt = self.nan_cnt = 0
        self.sat_st = self.nan_st = 0

    @staticmethod
    def term(ca, cb):
        sa, ma, ea, na = fp8_decode(ca)
        sb, mb, eb, nb = fp8_decode(cb)
        if na or nb:
            return 0, 1
        mag = (ma * mb) << (ea + eb - 2)
        return (-mag if sa ^ sb else mag), 0

    def execute(self, a, b):
        A = self.ACCW
        lim = 1 << (A - 1)
        if not self.accum:
            self.acc = 0
        sat = nan = 0
        cyc = 0
        for k in range(0, self.N, self.LANES):
            cyc += 1
            chunk = 0
            for j in range(k, k + self.LANES):
                t, n_ = self.term(a[j], b[j])
                chunk += t
                nan |= n_
            sm = self.acc + chunk
            if not fits(sm, A):
                sm = lim - 1 if sm > 0 else -lim
                sat = 1
            self.acc = sm
        p, ep, g, s = self.acc, -18, 0, 0
        while True:
            cyc += 1
            if not fits(p, 16):
                s |= g
                g = p & 1
                p >>= 1
                ep += 1
            else:
                p += g & (s | (p & 1))
                break
        while True:
            cyc += 1
            if not fits(p, 16):
                p >>= 1
                ep += 1
            else:
                break
        self.res_m, self.res_e = (p, ep) if p else (0, 0)
        self.sat_cnt = min(255, self.sat_cnt + sat)
        self.nan_cnt = min(255, self.nan_cnt + nan)
        self.sat_st |= sat
        self.nan_st |= nan
        return self.res_m, self.res_e, cyc

    def value(self):
        return self.res_m * 2.0 ** self.res_e
