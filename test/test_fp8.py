# SPDX-License-Identifier: Apache-2.0
# Regression for the FP8 (E4M3) baseline build:   make -B BASELINE=fp8
import random

import cocotb

from bfp_model import Fp8Model
from test import setup, OP, N, LANES, GL, no_contention, s8, s16

SPECIAL = [0x00, 0x80, 0x01, 0x81, 0x07, 0x08, 0x38, 0xB8, 0x7E, 0xFE, 0x7F, 0xFF]  # 0,-0,subn,1,448,NaN


async def load_codes(h, which, codes):
    op = OP['LDA'] if which == 'A' else OP['LDB']
    await h.send(op, 0, start=1)                       # header byte ignored
    for i, c in enumerate(codes):
        await h.send(op, c, last=int(i == len(codes) - 1))


async def run(h, m, a, b, label):
    await load_codes(h, 'A', a)
    await load_codes(h, 'B', b)
    busy = await h.execute()
    em, ee, cyc = m.execute(a, b)
    v = await h.read(OP['RD'], 7)
    got = (s16(v[0] | v[1] << 8), s8(v[2]))
    assert got == (em, ee), f"{label}: DUT {got} != model {(em, ee)}"
    assert v[4] == m.nan_cnt and v[6] == m.sat_cnt, f"{label}: counters"
    if not GL:
        assert busy == cyc, f"{label}: busy {busy} != model {cyc}"
    return got


@cocotb.test()
async def test_fp8_id_specials_random(dut):
    h, _ = await setup(dut)
    v = await h.read(OP['DIAG'], 8)
    assert v[7] == 0xF8, "FP8 baseline ID"
    m = Fp8Model(N, 44, LANES)
    rng = random.Random(8)
    # 1.0 . 1.0 x N
    got = await run(h, m, [0x38] * N, [0x38] * N, "ones")
    assert got[0] * 2.0 ** got[1] == float(N)
    # specials: subnormals, signed zero, max, NaN (counted, contributes 0)
    for k in range(4):
        a = [rng.choice(SPECIAL) for _ in range(N)]
        b = [rng.choice(SPECIAL) for _ in range(N)]
        await run(h, m, a, b, f"special{k}")
    for k in range(40):
        a = [rng.randrange(256) for _ in range(N)]
        b = [rng.randrange(256) for _ in range(N)]
        await run(h, m, a, b, f"rnd{k}")
    no_contention(dut)


@cocotb.test()
async def test_fp8_accumulate_and_saturate(dut):
    h, _ = await setup(dut)
    m = Fp8Model(N, 44, LANES)
    await h.config(adapt=0, accum=1)
    m.accum = 1
    big = [0x7E] * N                                    # 448 * 448 per element
    await load_codes(h, 'A', big)
    await load_codes(h, 'B', big)
    nblk = int(2 ** 43 / (N * 196 * 2 ** 28)) + 3       # 0x7E = 14 x 2^5; beyond 44 bits
    for _ in range(nblk):
        await h.execute()
        m.execute(big, big)
    v = await h.read(OP['RD'], 7)
    assert (s16(v[0] | v[1] << 8), s8(v[2])) == (m.res_m, m.res_e)
    assert v[6] == m.sat_cnt and v[6] > 0 and (v[3] >> 3) & 1
    no_contention(dut)
