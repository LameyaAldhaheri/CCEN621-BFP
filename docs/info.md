<!---
This file is used to generate your project datasheet.
-->

## How it works

A block-floating-point (BFP) dot-product engine. Each operand vector is sent
as one **shared exponent** byte followed by **N mantissa bytes** (N = 8 in the
tapeout build). The engine quantizes each mantissa to the selected precision
(round-to-nearest-even with saturation), forms the exact integer dot product
with one multiplier, aligns it to the accumulator exponent, accumulates in a
24-bit fixed-point accumulator and returns a 16-bit signed mantissa plus a
shared exponent: `result = M × 2^E`.

**Novel element – adaptive exponent tracker.** Simple on-chip statistics drive
the accumulator exponent:

* *overflow* (the aligned block or the sum would not fit): the accumulator is
  shifted right and its exponent raised instead of saturating;
* *underflow* (aligning a small block discarded nonzero bits): the accumulator
  is shifted left while it keeps more than 2 spare sign bits, lowering the
  exponent so later small blocks keep their precision.

Event counters (`ovf_cnt`, `unf_cnt`, `sat_cnt`) are readable. Setting
`adapt = 0` with CFG freezes the exponent after the first block and
saturates on overflow. That is an in-silicon ablation of the novel element.
Two baseline cores with the same protocol can be built for area/timing
comparison: uniform INT8 fixed point (`-DBASELINE_INT8`) and per-element FP8
E4M3 with an exact 44-bit accumulator (`-DBASELINE_FP8`).

### Command protocol

| `ui_in[7:5]` opcode | meaning |
|---|---|
| 0 NOP | idle |
| 1 CFG | data byte: bit0 = adapt (reset 1), bit1 = accumulate across EXECs (reset 0) |
| 2 LOAD_A / 3 LOAD_B | packet: START byte = exponent (signed, −16…15), then N mantissa bytes, LAST on the final one |
| 4 EXEC | compute (busy until done) |
| 5 READ | idx 0/1 = result mantissa LSB/MSB, 2 = exponent, 3 = flags, 4 = ovf_cnt, 5 = unf_cnt, 6 = sat_cnt |
| 6 CLEAR | clear accumulator, counters, error; aborts a running block |
| 7 DIAG | idx 0..2 = accumulator, 3 = accumulator exponent, 6 = {N, MW}, 7 = ID 0xBF |

`ui_in[4:3]` precision mode (sent with the exponent byte): 0 = 8-bit, 1 = 6-bit,
2 = 4-bit mantissa. All three are legal in the tapeout build (MW = 8);
mode 3 sets ERROR. `ui_in[2]` START, `ui_in[1]` LAST, and `ui_in[0]`
VALID, where a byte is taken on each rising edge of VALID.

Malformed packets (mantissa without header, early/missing LAST, bad exponent,
illegal mode, EXEC without operands, LOAD/CFG while busy) set the sticky ERROR
flag `uo_out[3]`. CLEAR resets it.

## How to test

All inputs are synchronized (2 flip-flops), so keep each level stable for at
least 4 clock cycles.

1. Reset. `uo_out` reads `0x01` (READY).
2. LOAD_A: set `ui_in = 010_00_1_0_0` (LOAD_A, mode 0, START) with the exponent
   on `uio`, pulse VALID. Then send 8 mantissa bytes (START = 0), with LAST = 1
   on the 8th.
3. LOAD_B the same way with opcode 3. `uo_out[4]` goes high.
4. EXEC (opcode 4, pulse VALID) and wait for `uo_out[2]` (DONE).
5. READ: **stop driving `uio`**, set opcode 5 and wait for `uo_out[7]` = 1
   (bus turnaround). Pulse VALID with START = 1 and read byte 0 on `uio`, then
   pulse VALID (START = 0) for bytes 1, 2, …
6. Before driving `uio` again, set another opcode and wait for `uo_out[7]` = 0.

Example: A and B both have exponent 0 and eight mantissas 0x10 (= 16), mode 0.
The engine returns M = 2048, E = 0, i.e. 8 × (16 × 16) = 2048.

## External hardware

None. Any microcontroller (e.g., the Tiny Tapeout RP2040 demo board) can act as
host.
