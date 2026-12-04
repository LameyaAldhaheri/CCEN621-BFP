# SPDX-License-Identifier: Apache-2.0
# Regression for the controlled INT8 fixed-point baseline build
#   make -B BASELINE=yes
import random

import cocotb

from bfp_model import Int8Model
from test import setup, OP, N, no_contention

ACCW = 24                                   # ACCW_BL in project.v


async def read_acc(h):
    v = await h.read(OP['RD'], 8)
    acc = v[0] | v[1] << 8 | v[2] << 16
    if acc & 0x800000:
        acc -= 1 << 24
    return acc, v[3], v[6], v[7]


@cocotb.test()
async def test_baseline_id_and_random(dut):
    h, _ = await setup(dut)
    v = await h.read(OP['DIAG'], 8)
    assert v[7] == 0x18, "baseline ID"
    m = Int8Model(N, ACCW)
    rng = random.Random(7)
    for i in range(60):
        if i == 30:
            await h.config(adapt=0, accum=1)
            m.accum = 1
        a = [rng.randint(-128, 127) for _ in range(N)]
        b = [rng.randint(-128, 127) for _ in range(N)]
        await h.load('A', rng.randint(-16, 15), a)      # exponent ignored
        await h.load('B', rng.randint(-16, 15), b)
        await h.execute()
        exp = m.execute(a, b)
        acc, flags, sat, blk = await read_acc(h)
        assert acc == exp, f"blk {i}: {acc} != {exp}"
    no_contention(dut)


@cocotb.test()
async def test_baseline_saturation(dut):
    h, _ = await setup(dut)
    m = Int8Model(N, ACCW)
    m.accum = 1
    await h.config(adapt=0, accum=1)
    a = [127] * N
    await h.load('A', 0, a)
    await h.load('B', 0, a)
    nblk = int(1.08 * 2 ** (ACCW - 1) / (N * 127 * 127)) + 1
    for _ in range(nblk):
        await h.execute()
        m.execute(a, a)
    acc, flags, sat, blk = await read_acc(h)
    assert acc == (1 << (ACCW - 1)) - 1 == m.acc
    assert sat == m.sat_cnt and sat > 0 and (flags >> 3) & 1
    no_contention(dut)
