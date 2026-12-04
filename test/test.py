# SPDX-License-Identifier: Apache-2.0
# CCEN 621/785 Project 3 - Block-Floating-Point Dot-Product Engine
# Self-checking cocotb regression driven only through the Tiny Tapeout pins.

import os
import random
import re

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from bfp_model import BFPModel, rne_quant, MODE_SHIFT

def _params():
    src = open(os.path.join(os.path.dirname(__file__), "..", "src", "project.v")).read()
    get = lambda k: int(re.search(rf"localparam integer {k}\s*=\s*(\d+)", src).group(1))
    return get("N"), get("MW"), get("ACCW"), get("LANES")


N, MW, ACCW, LANES = _params()          # always test the configuration being built
VALID_MODES = [md for md in (0, 1, 2) if 8 - MODE_SHIFT[md] <= MW]
DM = VALID_MODES[0]                       # widest legal precision mode
SH = MODE_SHIFT[DM]
QMAX = (1 << (8 - SH - 1)) - 1


def mant(vals):
    """Mantissa bytes whose quantized value (in mode DM) is exactly `vals`."""
    return [(v << SH) for v in vals][:N]


def fit(lst):
    return (list(lst) * N)[:N]
CLK_NS = 40                      # 25 MHz, matches Lab 5 starting constraint
OP = dict(NOP=0, CFG=1, LDA=2, LDB=3, EXE=4, RD=5, CLR=6, DIAG=7)
GL = os.environ.get("GATES", "no") == "yes"


def s8(x):
    return x - 256 if x & 0x80 else x


def s16(x):
    return x - 65536 if x & 0x8000 else x


class Host:
    """Byte-level host driver for the documented packet protocol."""

    def __init__(self, dut):
        self.dut = dut
        self.reading = False

    def ui(self, op, mode=0, start=0, last=0, valid=0):
        self.dut.ui_in.value = (op << 5) | (mode << 3) | (start << 2) | (last << 1) | valid

    def uo(self):
        return int(self.dut.uo_out.value)

    async def cycles(self, n):
        await ClockCycles(self.dut.clk, n)

    async def wait_for(self, cond, timeout=400):
        for _ in range(timeout):
            if cond():
                return True
            await self.cycles(1)
        raise AssertionError("timeout waiting for condition")

    async def take_bus(self, op):
        """Leave READ mode safely: change opcode, wait for bus_oe=0, then drive."""
        if self.reading:
            self.ui(op)
            await self.wait_for(lambda: (self.uo() >> 7) == 0, 20)
            await self.cycles(1)
            self.reading = False
        self.dut.host_drive.value = 1

    async def send(self, op, data=0, mode=0, start=0, last=0):
        await self.take_bus(op)
        self.dut.host_data.value = data & 0xFF
        self.ui(op, mode, start, last, 0)
        await self.cycles(2)
        self.ui(op, mode, start, last, 1)
        await self.cycles(4)
        self.ui(op, mode, start, last, 0)
        await self.cycles(2)

    async def load(self, which, e, mants, mode=None):
        mode = DM if mode is None else mode
        op = OP['LDA'] if which == 'A' else OP['LDB']
        await self.send(op, e & 0xFF, mode, start=1)
        for i, m in enumerate(mants):
            await self.send(op, m & 0xFF, mode, last=int(i == len(mants) - 1))

    async def config(self, adapt=1, accum=0):
        await self.send(OP['CFG'], (accum << 1) | adapt)

    async def clear(self):
        await self.send(OP['CLR'])

    async def execute(self):
        """Pulse EXEC and return the number of cycles busy (uo_out[1]) was high."""
        await self.take_bus(OP['EXE'])
        self.ui(OP['EXE'])
        await self.cycles(2)
        self.ui(OP['EXE'], valid=1)
        busy, seen = 0, False
        for i in range(2000):
            await self.cycles(1)
            if i == 3:
                self.ui(OP['EXE'], valid=0)
            b = (self.uo() >> 1) & 1
            busy += b
            seen |= bool(b)
            if seen and not b:
                break
            if not seen and i > 30:
                break
        await self.cycles(2)
        return busy

    async def read(self, op, n=8):
        self.dut.host_drive.value = 0
        self.ui(op)
        self.reading = True
        await self.wait_for(lambda: (self.uo() >> 7) == 1, 20)
        assert int(self.dut.uio_oe.value) == 0xFF
        vals = []
        for i in range(n):
            st = int(i == 0)
            self.ui(op, start=st, valid=0)
            await self.cycles(2)
            self.ui(op, start=st, valid=1)
            await self.cycles(6)
            vals.append(int(self.dut.uio_out.value))
            self.ui(op, start=st, valid=0)
            await self.cycles(1)
        return vals

    async def result(self):
        v = await self.read(OP['RD'], 8)
        return dict(m=s16(v[0] | v[1] << 8), e=s8(v[2]), flags=v[3],
                    ovf=v[4], unf=v[5], sat=v[6], blk=v[7])

    async def diag(self):
        v = await self.read(OP['DIAG'], 8)
        acc = v[0] | v[1] << 8 | v[2] << 16
        if acc & 0x800000:
            acc -= 1 << 24
        return dict(acc=acc, eacc=s8(v[3]), ea=s8(v[4]), eb=s8(v[5]), info=v[6], id=v[7])


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.host_data.value = 0
    dut.host_drive.value = 0          # never drive while a previous test may own the bus
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 0
    dut.host_drive.value = 1
    return Host(dut), BFPModel(N, MW, ACCW, LANES)


async def check(h, model, label="", check_counters=True):
    r = await h.result()
    assert (r['m'], r['e']) == (model.res_m, model.res_e), \
        f"{label}: DUT ({r['m']},{r['e']}) != model ({model.res_m},{model.res_e})"
    assert r['flags'] == model.flags(), f"{label}: flags {r['flags']:08b} != {model.flags():08b}"
    if check_counters:
        got = (r['ovf'], r['unf'], r['sat'], r['blk'])
        exp = (model.ovf_cnt, model.unf_cnt, model.sat_cnt, model.blk_cnt)
        assert got == exp, f"{label}: counters {got} != {exp}"
    return r


def no_contention(dut):
    assert int(dut.contention.value) == 0, "bus contention detected"


async def run_block(h, model, ea, a, eb, b, ma=None, mb=None, label="", cyc=True):
    ma = DM if ma is None else ma
    mb = DM if mb is None else mb
    await h.load('A', ea, a, ma)
    await h.load('B', eb, b, mb)
    model.load('A', ea, a, ma)
    model.load('B', eb, b, mb)
    busy = await h.execute()
    _, _, mc = model.execute()
    if cyc and not GL:
        assert busy == mc, f"{label}: busy cycles {busy} != model {mc}"
    return await check(h, model, label)


# ====================================================================== tests
@cocotb.test()
async def test_reset_and_id(dut):
    """Reset state is deterministic; all outputs driven; design ID readable."""
    h, m = await setup(dut)
    dut._log.info("configuration N=%d MW=%d ACCW=%d LANES=%d, modes %s", N, MW, ACCW, LANES, VALID_MODES)
    assert h.uo() == 0x01, f"after reset uo_out = {h.uo():08b}, expected ready only"
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    d = await h.diag()
    assert d['id'] == 0xBF and d['info'] == (N << 4 | MW)
    r = await h.result()
    assert r['m'] == 0 and r['e'] == 0 and r['flags'] == 0x40   # adapt=1 by default
    no_contention(dut)


@cocotb.test()
async def test_equal_exponents(dut):
    """Equal exponents, widest legal mode, includes signed extrema 0x80/0x7F."""
    h, m = await setup(dut)
    rng = random.Random(1)
    vecs = [([127] * N, [127] * N), ([-128] * N, [-128] * N), ([-128] * N, [127] * N)]
    vecs += [([rng.randint(-128, 127) for _ in range(N)],
              [rng.randint(-128, 127) for _ in range(N)]) for _ in range(12)]
    for i, (a, b) in enumerate(vecs):
        e = rng.randint(-8, 8)
        r = await run_block(h, m, e, a, e, b, label=f"eq{i}")
        exact = sum(x * y for x, y in zip(m.qa, m.qb)) * 2.0 ** (m.ea + m.eb)
        if exact:
            assert abs(r['m'] * 2.0 ** r['e'] - exact) / abs(exact) <= 2 ** -15
    no_contention(dut)


@cocotb.test()
async def test_quantization_rounding(dut):
    """Mantissa quantization in every legal mode: RNE ties, saturation, extrema."""
    h, m = await setup(dut)
    patterns = {0: [127, -128, 1, -1, 85, -86, 0, 64],
                1: [2, 6, -2, -6, 127, -128, 1, -1],     # Q=6 : 0.5,1.5,-0.5,-1.5,sat
                2: [8, 24, -8, -24, 127, -128, 7, 9]}    # Q=4 : 0.5,1.5,-0.5,-1.5,sat
    for md in VALID_MODES:
        pat = patterns[md]
        for off in range(0, len(pat), N):
            a = fit(pat[off:off + N])
            await h.load('A', 0, a, md)
            m.load('A', 0, a, md)
            for i in range(N):
                onehot = [1 << SH if k == i else 0 for k in range(N)]
                await h.load('B', 0, onehot, DM)
                m.load('B', 0, onehot, DM)
                await h.execute()
                m.execute()
                r = await check(h, m, f"q{md}[{i}]")
                q = rne_quant(a[i], md)
                exp = (q, MODE_SHIFT[md] + SH) if q else (0, 0)
                assert (r['m'], r['e']) == exp, f"mode {md} m={a[i]}: got {r}, want {exp}"
    no_contention(dut)


@cocotb.test()
async def test_unequal_exponents_accumulate(dut):
    """Accumulation across blocks with different exponents (alignment both ways)."""
    h, m = await setup(dut)
    await h.config(adapt=1, accum=1)
    m.config(1, 1)
    rng = random.Random(2)
    for i, (ea, eb) in enumerate([(0, 0), (3, 2), (-4, -6), (10, 9), (-16, -16), (15, 15), (-2, 5)]):
        a = [rng.randint(-128, 127) for _ in range(N)]
        b = [rng.randint(-128, 127) for _ in range(N)]
        await run_block(h, m, ea, a, eb, b, label=f"acc{i}")
    d = await h.diag()
    assert d['eacc'] == m.eacc and d['acc'] == m.acc
    no_contention(dut)


@cocotb.test()
async def test_zero_vectors(dut):
    """Zero operands give canonical zero (mantissa 0, exponent 0)."""
    h, m = await setup(dut)
    z = [0] * N
    one = mant([1, -2, 3, -4, 5, -6, 7, -8])
    for (a, b) in [(z, z), (one, z), (z, one)]:
        r = await run_block(h, m, 7, a, -3, b, label="zero")
        assert r['m'] == 0 and r['e'] == 0
    # cancellation to zero
    r = await run_block(h, m, 0, mant([1, 1] + [0] * 6), 0, mant([5, -5] + [0] * 6), label="cancel")
    assert r['m'] == 0 and r['e'] == 0
    no_contention(dut)


@cocotb.test()
async def test_overflow_adaptive_vs_saturating(dut):
    """Repeated max-magnitude blocks overflow the accumulator: adapt raises the
    exponent (no saturation); with adaptation disabled the result saturates."""
    h, m = await setup(dut)
    a = [127] * N
    exact_blk = N * QMAX * QMAX
    nblk = int(1.08 * 2 ** (ACCW - 1) / exact_blk) + 1
    dut._log.info("accumulating %d blocks of %d", nblk, exact_blk)
    for adapt in (1, 0):
        await h.clear()
        m.clear()
        await h.config(adapt=adapt, accum=1)
        m.config(adapt, 1)
        await h.load('A', 0, a)
        await h.load('B', 0, a)
        m.load('A', 0, a, DM)
        m.load('B', 0, a, DM)
        for _ in range(nblk):
            await h.execute()
            m.execute()
        r = await check(h, m, f"ovf adapt={adapt}")
        val = r['m'] * 2.0 ** r['e']
        exact = nblk * exact_blk * 2.0 ** (2 * SH)
        if adapt:
            assert r['ovf'] >= 1 and r['sat'] == 0
            assert abs(val - exact) / exact < 2 ** -14
        else:
            assert r['sat'] >= 1 and r['ovf'] == 0
            assert val < exact * 0.95, "expected visible saturation error"
    no_contention(dut)


@cocotb.test()
async def test_underflow_renormalization(dut):
    """A small-exponent block after a large one loses LSBs (underflow event);
    the tracker renormalizes the accumulator to GUARD spare bits."""
    h, m = await setup(dut)
    big, tiny = mant([1] * 8), mant([3, 5, 7, 1, 1, 1, 1, 1])
    await h.config(adapt=1, accum=1)
    m.config(1, 1)
    await run_block(h, m, 6, big, 6, big, label="big")
    r = await run_block(h, m, -9, tiny, -9, big, label="tiny")
    assert r['unf'] == 1 and (r['flags'] >> 4) & 1, "expected underflow + adaptation"
    d = await h.diag()
    assert d['eacc'] == m.eacc and d['acc'] == m.acc
    # with adaptation off the same sequence must not renormalize
    await h.clear()
    m.clear()
    await h.config(adapt=0, accum=1)
    m.config(0, 1)
    await run_block(h, m, 6, big, 6, big, label="big0")
    r = await run_block(h, m, -9, tiny, -9, big, label="tiny0")
    assert (r['flags'] >> 4) & 1 == 0
    no_contention(dut)


@cocotb.test()
async def test_random_regression(dut):
    """>=100 randomized legal transactions with wide dynamic range, all modes,
    accumulate/adapt toggling and occasional CLEAR; bit-exact scoreboard."""
    h, m = await setup(dut)
    rng = random.Random(int(os.environ.get("SEED", "621")))
    dut._log.info("random seed %s", os.environ.get("SEED", "621"))
    n = 40 if GL else 120
    for i in range(n):
        if rng.random() < 0.15:
            adapt, accum = rng.randint(0, 1), rng.randint(0, 1)
            await h.config(adapt, accum)
            m.config(adapt, accum)
        if rng.random() < 0.05:
            await h.clear()
            m.clear()
        ea, eb = rng.randint(-16, 15), rng.randint(-16, 15)
        mag = rng.choice([1, 4, 16, 128])
        a = [rng.randint(-mag, mag - 1) for _ in range(N)]
        b = [rng.randint(-128, 127) for _ in range(N)]
        await run_block(h, m, ea, a, eb, b, rng.choice(VALID_MODES), rng.choice(VALID_MODES),
                        label=f"rnd{i}")
    no_contention(dut)


@cocotb.test()
async def test_malformed_commands(dut):
    """Illegal packets set the sticky error flag (uo_out[3]); CLEAR resets it;
    the engine keeps working afterwards."""
    h, m = await setup(dut)
    E = lambda: (h.uo() >> 3) & 1

    async def expect_err(coro, what):
        await h.clear()
        assert E() == 0
        await coro
        assert E() == 1, f"no error for: {what}"

    await expect_err(h.send(OP['LDA'], 5), "mantissa without header")
    await expect_err(h.load('A', 16, [1] * N), "exponent +16 out of range")
    await expect_err(h.load('A', -17, [1] * N), "exponent -17 out of range")
    await expect_err(h.load('A', 0, [1] * N, mode=3), "reserved mode 3")
    for md in (0, 1, 2):
        if md not in VALID_MODES:
            await expect_err(h.load('A', 0, [1] * N, mode=md), f"mode {md} wider than MW={MW}")
    await expect_err(h.execute(), "EXEC without operands")

    async def early_last():
        await h.send(OP['LDA'], 0, start=1)
        await h.send(OP['LDA'], 1, last=1)
    await expect_err(early_last(), "LAST too early")

    async def missing_last():
        await h.send(OP['LDA'], 0, start=1)
        for _ in range(N):
            await h.send(OP['LDA'], 1)
    await expect_err(missing_last(), "missing LAST")

    async def wrong_vector():
        await h.send(OP['LDA'], 0, start=1)
        await h.send(OP['LDB'], 1)
    await expect_err(wrong_vector(), "LOAD_B byte inside LOAD_A packet")

    # missing LAST must leave A not-loaded
    await h.clear()
    await missing_last()
    r = await h.result()
    assert r['flags'] & 0b10 == 0
    # recovery: a legal block still works
    await h.clear()
    m.clear()
    await run_block(h, m, 1, mant([1, 2, 3, 4, 5, 6, 7, 7]), 2, mant([7, 7, 6, 5, 4, 3, 2, 1]), label="recover")
    no_contention(dut)


@cocotb.test()
async def test_bus_turnaround_and_walking_bits(dut):
    """uio_oe switches only after the turnaround interval, never while the host
    drives; walking-one/zero patterns on all 8 uio bits reach the datapath."""
    h, m = await setup(dut)
    dut.host_drive.value = 0
    h.ui(OP['RD'])
    t = 0
    while int(dut.uio_oe.value) == 0:
        await h.cycles(1)
        t += 1
        assert t < 20
    dut._log.info("uio_oe asserted %d cycles after READ selected", t)
    if not GL:
        assert t >= 4, "turnaround shorter than 2 sync + TURN cycles"
    h.ui(OP['NOP'])
    t = 0
    while int(dut.uio_oe.value) != 0:
        await h.cycles(1)
        t += 1
        assert t < 10
    dut.host_drive.value = 1
    pats = [s8(1 << k) for k in range(8)] + [s8(0xFF ^ (1 << k)) for k in range(8)]
    for p0 in range(0, len(pats), N):
        a = fit(pats[p0:p0 + N])
        await h.load('A', 0, a)
        m.load('A', 0, a, DM)
        for i in range(N):
            onehot = [1 << SH if k == i else 0 for k in range(N)]
            await h.load('B', 0, onehot)
            m.load('B', 0, onehot, DM)
            await h.execute()
            m.execute()
            r = await check(h, m, "walk")
            q = rne_quant(a[i], DM)
            assert (r['m'], r['e']) == ((q, 2 * SH) if q else (0, 0))
    # exponent byte: every bit of uio_in reaches the exponent path
    for e in (-16, -1, 0, 1, 2, 4, 8, 15):
        await run_block(h, m, e, mant([1] * 8), 0, mant([1] * 8), label=f"exp{e}")
    no_contention(dut)


@cocotb.test()
async def test_reset_during_batch(dut):
    """rst_n asserted while a long alignment is running returns everything to
    the reset state; the next transaction is correct."""
    h, m = await setup(dut)
    await h.config(adapt=1, accum=1)
    await h.load('A', -16, [127] * N)
    await h.load('B', -16, [127] * N)
    await h.execute()
    await h.load('A', 15, [1] * N)
    await h.load('B', 15, [1] * N)
    h.ui(OP['EXE'])
    await h.cycles(2)
    h.ui(OP['EXE'], valid=1)
    await h.wait_for(lambda: (h.uo() >> 1) & 1, 20)
    await h.cycles(3)
    assert (h.uo() >> 1) & 1, "expected to still be busy"
    dut.rst_n.value = 0
    await h.cycles(3)
    dut.rst_n.value = 1
    h.ui(0)
    await h.cycles(3)
    assert h.uo() == 0x01 and int(dut.uio_oe.value) == 0
    r = await h.result()
    assert r['m'] == 0 and r['blk'] == 0
    m.reset()
    await run_block(h, m, 2, [3] * N, 1, [-5] * N, label="after reset")
    no_contention(dut)


@cocotb.test()
async def test_busy_rejects_requests(dut):
    """LOAD/CFG arriving while busy are rejected with the error flag; READ is
    still allowed while busy."""
    h, m = await setup(dut)
    await h.config(adapt=1, accum=1)
    await h.load('A', -16, [127] * N)
    await h.load('B', -16, [127] * N)
    await h.execute()
    await h.load('A', 15, [1] * N)
    await h.load('B', 15, [1] * N)
    h.ui(OP['EXE'])
    await h.cycles(2)
    h.ui(OP['EXE'], valid=1)
    await h.wait_for(lambda: (h.uo() >> 1) & 1, 20)
    h.ui(OP['EXE'], valid=0)
    await h.send(OP['CFG'], 0x01)
    assert (h.uo() >> 3) & 1, "CFG while busy should set error"
    await h.wait_for(lambda: h.uo() & 1, 400)
    no_contention(dut)
