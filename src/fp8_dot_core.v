/*
 * CCEN 621/785 Project 3 - FP8 (OCP E4M3) baseline, requested by the instructor
 * fp8_dot_core.v : per-element floating-point operands, same host protocol and
 * same result format (16-bit mantissa + exponent) as bfp_dot_core.
 *
 * E4M3 byte: s eeee mmm, bias 7, e = 0 subnormal (0.mmm x 2^-6),
 * S.1111.111 = NaN (no infinities). Max normal = 448.
 *
 * Every product is exact: significands (4b x 4b) are shifted by the exponent
 * sum into a fixed-point (Kulisch-style) accumulator, so the only error is the
 * FP8 encoding of the inputs. LSB of the accumulator = 2^-18.
 *   acc += sign * (sa*sb) << (ea' + eb' - 2),   ea' = max(e, 1)
 * NaN operands contribute 0, set the sticky NaN flag and count in nan_cnt.
 * Overflow of ACCW saturates and counts in sat_cnt.
 *
 * READ : 0/1 mantissa, 2 exponent, 3 flags, 4 nan_cnt, 6 sat_cnt.
 * DIAG : 0..5 accumulator (48-bit sign-extended), 7 = ID 0xF8.
 * The exponent header byte of LOAD packets is accepted and ignored.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module fp8_dot_core #(
    parameter integer N     = 8,
    parameter integer ACCW  = 44,
    parameter integer LANES = 1
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       stb,
    input  wire [2:0] op,
    input  wire [1:0] mode,
    input  wire       start,
    input  wire       last,
    input  wire [7:0] din,
    output wire [6:0] status,
    output reg  [7:0] rdata
);
  localparam integer NB   = (N > 1) ? $clog2(N) : 1;
  localparam integer NCH  = N / LANES;
  localparam integer CW   = (NCH > 1) ? $clog2(NCH) : 1;
  localparam integer LB   = (LANES > 1) ? $clog2(LANES) : 0;
  localparam integer TW   = 37;                    // signed term: 8b x 2^28
  localparam integer SW   = TW + LB;               // chunk sum width
  localparam integer OUTW = 16;
  localparam [CW-1:0] LASTCH = NCH[CW-1:0] - 1'b1;
  localparam [NB-1:0] LASTEL = N[NB-1:0] - 1'b1;

  localparam [2:0] OP_CFG = 3'd1, OP_LDA = 3'd2, OP_LDB = 3'd3, OP_EXE = 3'd4,
                   OP_RD  = 3'd5, OP_CLR = 3'd6, OP_DIAG = 3'd7;
  localparam [1:0] S_IDLE = 2'd0, S_MUL = 2'd1, S_OUT = 2'd2, S_OUTRND = 2'd3;

  localparam signed [ACCW-1:0] ACC_MAX = {1'b0, {(ACCW-1){1'b1}}};
  localparam signed [ACCW-1:0] ACC_MIN = {1'b1, {(ACCW-1){1'b0}}};

  reg [1:0]             st;
  reg                   cfg_accum;
  reg [N*8-1:0]         a_flat, b_flat;
  reg                   a_ok, b_ok, ld_act, ld_vec;
  reg [NB-1:0]          ld_cnt;
  reg signed [ACCW-1:0] acc, p_reg;
  reg signed [9:0]      ep_reg;
  reg                   g_b, s_b;
  reg [CW-1:0]          mul_idx;
  reg                   done, err, sat_st, nan_st, sat_blk, nan_blk;
  reg [7:0]             sat_cnt, nan_cnt;
  reg [2:0]             rd_idx;
  wire busy = (st != S_IDLE);

  // ---------------------------------------------------------------- products
  wire signed [TW-1:0] term [0:LANES-1];
  wire [LANES-1:0]     is_nan;
  genvar gl;
  generate
    for (gl = 0; gl < LANES; gl = gl + 1) begin : g_mul
      wire [7:0] xa = a_flat[(mul_idx*LANES + gl)*8 +: 8];
      wire [7:0] xb = b_flat[(mul_idx*LANES + gl)*8 +: 8];
      wire       na = (xa[6:3] == 4'hF) && (xa[2:0] == 3'h7);
      wire       nb = (xb[6:3] == 4'hF) && (xb[2:0] == 3'h7);
      wire [3:0] sa = {|xa[6:3], xa[2:0]};             // hidden bit
      wire [3:0] sb = {|xb[6:3], xb[2:0]};
      wire [3:0] ea = (xa[6:3] == 4'h0) ? 4'h1 : xa[6:3];
      wire [3:0] eb = (xb[6:3] == 4'h0) ? 4'h1 : xb[6:3];
      wire [4:0] sh = {1'b0, ea} + {1'b0, eb} - 5'd2;  // 0..28
      wire [7:0] mag8 = sa * sb;                        // natural 8-bit product
      wire [TW-2:0] mag = {{(TW-9){1'b0}}, mag8} << sh;
      assign is_nan[gl] = na | nb;
      assign term[gl] = (na | nb) ? {TW{1'b0}}
                      : ((xa[7] ^ xb[7]) ? -$signed({1'b0, mag}) : $signed({1'b0, mag}));
    end
  endgenerate

  reg signed [SW-1:0] chunk_sum;
  integer j;
  always @* begin
    chunk_sum = {SW{1'b0}};
    for (j = 0; j < LANES; j = j + 1)
      chunk_sum = chunk_sum + {{(SW-TW){term[j][TW-1]}}, term[j]};
  end

  wire signed [ACCW:0]   sum    = $signed({acc[ACCW-1], acc}) + $signed({{(ACCW+1-SW){chunk_sum[SW-1]}}, chunk_sum});
  wire                   sum_ov = sum[ACCW] ^ sum[ACCW-1];
  wire signed [ACCW-1:0] acc_nx = sum_ov ? (sum[ACCW] ? ACC_MIN : ACC_MAX) : sum[ACCW-1:0];

  wire [ACCW-OUTW:0] top16 = p_reg[ACCW-1 : OUTW-1];
  wire fit16 = (&top16) | ~(|top16);
  wire p_rnd = g_b & (s_b | p_reg[0]);

  always @(posedge clk) begin
    if (!rst_n) begin
      st <= S_IDLE; cfg_accum <= 1'b0;
      a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0; ld_vec <= 1'b0; ld_cnt <= 0;
      acc <= 0; p_reg <= 0; ep_reg <= 0; g_b <= 1'b0; s_b <= 1'b0; mul_idx <= 0;
      done <= 1'b0; err <= 1'b0; sat_st <= 1'b0; nan_st <= 1'b0;
      sat_blk <= 1'b0; nan_blk <= 1'b0; sat_cnt <= 0; nan_cnt <= 0; rd_idx <= 0;
    end else begin
      case (st)
        S_MUL: begin
          acc     <= acc_nx;
          sat_blk <= sat_blk | sum_ov;
          nan_blk <= nan_blk | (|is_nan);
          mul_idx <= mul_idx + 1'b1;
          if (mul_idx == LASTCH) begin
            p_reg <= acc_nx; ep_reg <= -10'sd18; g_b <= 1'b0; s_b <= 1'b0;
            st <= S_OUT;
          end
        end
        S_OUT: begin                      // normalize to 16 bits, RNE
          if (!fit16) begin
            s_b <= s_b | g_b; g_b <= p_reg[0];
            p_reg <= p_reg >>> 1; ep_reg <= ep_reg + 1'b1;
          end else begin
            p_reg <= p_reg + {{(ACCW-1){1'b0}}, p_rnd};
            g_b <= 1'b0; s_b <= 1'b0;
            st <= S_OUTRND;
          end
        end
        S_OUTRND: begin
          if (!fit16) begin
            p_reg <= p_reg >>> 1; ep_reg <= ep_reg + 1'b1;
          end else begin
            if (p_reg == 0) ep_reg <= 10'sd0;
            done    <= 1'b1;
            sat_st  <= sat_st | sat_blk;
            nan_st  <= nan_st | nan_blk;
            sat_cnt <= (sat_cnt == 8'hFF) ? sat_cnt : sat_cnt + {7'd0, sat_blk};
            nan_cnt <= (nan_cnt == 8'hFF) ? nan_cnt : nan_cnt + {7'd0, nan_blk};
            st <= S_IDLE;
          end
        end
        default: st <= S_IDLE;
      endcase

      if (stb) begin
        case (op)
          OP_CFG: if (busy) err <= 1'b1; else cfg_accum <= din[1];
          OP_LDA, OP_LDB: begin
            if (busy) err <= 1'b1;
            else if (start) begin
              ld_act <= 1'b1; ld_vec <= (op == OP_LDB); ld_cnt <= 0;
              if (op == OP_LDB) b_ok <= 1'b0; else a_ok <= 1'b0;
            end else if (!ld_act || (ld_vec != (op == OP_LDB))) begin
              err <= 1'b1; ld_act <= 1'b0;
            end else begin
              if (ld_cnt == LASTEL) begin
                ld_act <= 1'b0;
                if (last) begin if (ld_vec) b_ok <= 1'b1; else a_ok <= 1'b1; end
                else err <= 1'b1;
              end else if (last) begin ld_act <= 1'b0; err <= 1'b1; end
              else ld_cnt <= ld_cnt + 1'b1;
            end
          end
          OP_EXE: begin
            if (busy || !a_ok || !b_ok) err <= 1'b1;
            else begin
              st <= S_MUL; mul_idx <= 0; done <= 1'b0;
              sat_blk <= 1'b0; nan_blk <= 1'b0;
              if (!cfg_accum) acc <= 0;
            end
          end
          OP_RD, OP_DIAG: rd_idx <= start ? 3'd0 : rd_idx + 1'b1;
          OP_CLR: begin
            st <= S_IDLE; acc <= 0; p_reg <= 0; ep_reg <= 0;
            a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0; done <= 1'b0; err <= 1'b0;
            sat_st <= 1'b0; nan_st <= 1'b0; sat_cnt <= 0; nan_cnt <= 0;
          end
          default: ;
        endcase
      end
    end
  end

  // operand storage: no reset (qualified by a_ok / b_ok)
  wire wr_man = stb && !busy && !start && ld_act && (op == OP_LDA || op == OP_LDB)
                && (ld_vec == (op == OP_LDB));
  always @(posedge clk) begin
    if (wr_man) begin
      if (ld_vec) b_flat[ld_cnt*8 +: 8] <= din;
      else        a_flat[ld_cnt*8 +: 8] <= din;
    end
  end

  wire [47:0] acc48 = {{(48-ACCW+1){acc[ACCW-1]}}, acc[ACCW-2:0]};
  wire [7:0]  flags = {cfg_accum, 1'b0, 1'b0, nan_st, sat_st, err, a_ok, b_ok};

  always @* begin
    if (op == OP_DIAG) begin
      case (rd_idx)
        3'd0: rdata = acc48[7:0];
        3'd1: rdata = acc48[15:8];
        3'd2: rdata = acc48[23:16];
        3'd3: rdata = acc48[31:24];
        3'd4: rdata = acc48[39:32];
        3'd5: rdata = acc48[47:40];
        3'd7: rdata = 8'hF8;
        default: rdata = 8'h00;
      endcase
    end else begin
      case (rd_idx)
        3'd0: rdata = p_reg[7:0];
        3'd1: rdata = p_reg[15:8];
        3'd2: rdata = ep_reg[7:0];
        3'd3: rdata = flags;
        3'd4: rdata = nan_cnt;
        3'd6: rdata = sat_cnt;
        default: rdata = 8'h00;
      endcase
    end
  end

  assign status = {nan_st, sat_st, (a_ok & b_ok), err, done, busy, ~busy};

  wire _unused = &{1'b0, mode};
endmodule
