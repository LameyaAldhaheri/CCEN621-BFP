/*
 * CCEN 621/785 Project 3 - controlled baseline
 * int8_dot_core.v : uniform INT8 fixed-point dot-product engine, same vector
 * length N, same accumulator width, same host protocol as bfp_dot_core.
 * Exponent header bytes are accepted (protocol compatibility) but ignored;
 * there is no quantization, alignment, adaptation or normalization.
 * The accumulator saturates on overflow.
 *
 * READ map : 0..2 = accumulator (24-bit sign-extended), 3 = flags,
 *            6 = sat_cnt, 7 = blk_cnt, others 0.   DIAG idx 7 = ID 0x18.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module int8_dot_core #(
    parameter integer N     = 8,
    parameter integer ACCW  = 24,
    parameter integer LANES = 8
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
  localparam integer NB  = (N > 1) ? $clog2(N) : 1;
  localparam integer PW  = 16 + NB;
  localparam integer NCH = N / LANES;
  localparam integer CW  = (NCH > 1) ? $clog2(NCH) : 1;
  localparam [CW-1:0] LASTCH = NCH[CW-1:0] - 1'b1;
  localparam [NB-1:0] LASTEL = N[NB-1:0] - 1'b1;

  localparam [2:0] OP_CFG = 3'd1, OP_LDA = 3'd2, OP_LDB = 3'd3, OP_EXE = 3'd4,
                   OP_RD  = 3'd5, OP_CLR = 3'd6, OP_DIAG = 3'd7;
  localparam [1:0] S_IDLE = 2'd0, S_MUL = 2'd1, S_ADD = 2'd2;

  localparam signed [ACCW-1:0] ACC_MAX = {1'b0, {(ACCW-1){1'b1}}};
  localparam signed [ACCW-1:0] ACC_MIN = {1'b1, {(ACCW-1){1'b0}}};

  // Feasibility: PW = 16 + log2(N) must be <= ACCW-1 (checked by the sweep script).

  reg [1:0]             st;
  reg                   cfg_accum;
  reg [N*8-1:0]         a_flat, b_flat;
  reg                   a_ok, b_ok, ld_act, ld_vec;
  reg [NB-1:0]          ld_cnt;
  reg signed [ACCW-1:0] acc, p_reg;
  reg [CW-1:0]          mul_idx;
  reg                   done, err, sat_st, sat_blk;
  reg [7:0]             sat_cnt, blk_cnt;
  reg [2:0]             rd_idx;
  wire busy = (st != S_IDLE);

  wire signed [15:0] prod [0:LANES-1];          // natural-width products
  genvar gl;
  generate
    for (gl = 0; gl < LANES; gl = gl + 1) begin : g_mul
      wire signed [7:0] opa = a_flat[(mul_idx*LANES + gl)*8 +: 8];
      wire signed [7:0] opb = b_flat[(mul_idx*LANES + gl)*8 +: 8];
      assign prod[gl] = opa * opb;
    end
  endgenerate
  reg signed [PW-1:0] chunk_sum;
  integer j;
  always @* begin
    chunk_sum = {PW{1'b0}};
    for (j = 0; j < LANES; j = j + 1)
      chunk_sum = chunk_sum + {{(PW-16){prod[j][15]}}, prod[j]};
  end

  wire signed [ACCW:0] sum = $signed({acc[ACCW-1], acc}) + $signed({p_reg[ACCW-1], p_reg});
  wire sum_ov = sum[ACCW] ^ sum[ACCW-1];

  always @(posedge clk) begin
    if (!rst_n) begin
      st <= S_IDLE; cfg_accum <= 1'b0; a_flat <= 0; b_flat <= 0;
      a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0; ld_vec <= 1'b0; ld_cnt <= 0;
      acc <= 0; p_reg <= 0; mul_idx <= 0; done <= 1'b0; err <= 1'b0;
      sat_st <= 1'b0; sat_blk <= 1'b0; sat_cnt <= 0; blk_cnt <= 0; rd_idx <= 0;
    end else begin
      case (st)
        S_MUL: begin
          p_reg   <= p_reg + {{(ACCW-PW){chunk_sum[PW-1]}}, chunk_sum};
          mul_idx <= mul_idx + 1'b1;
          if (mul_idx == LASTCH) st <= S_ADD;
        end
        S_ADD: begin
          if (!sum_ov) acc <= sum[ACCW-1:0];
          else begin acc <= sum[ACCW] ? ACC_MIN : ACC_MAX; sat_st <= 1'b1; end
          if (sum_ov && sat_cnt != 8'hFF) sat_cnt <= sat_cnt + 1'b1;
          blk_cnt <= blk_cnt + 1'b1; done <= 1'b1; st <= S_IDLE;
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
              if (ld_vec) b_flat[ld_cnt*8 +: 8] <= din; else a_flat[ld_cnt*8 +: 8] <= din;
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
              st <= S_MUL; mul_idx <= 0; p_reg <= 0; done <= 1'b0;
              if (!cfg_accum) acc <= 0;
            end
          end
          OP_RD, OP_DIAG: rd_idx <= start ? 3'd0 : rd_idx + 1'b1;
          OP_CLR: begin
            st <= S_IDLE; acc <= 0; a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0;
            done <= 1'b0; err <= 1'b0; sat_st <= 1'b0; sat_cnt <= 0; blk_cnt <= 0;
          end
          default: ;
        endcase
      end
    end
  end

  wire [23:0] acc24 = {{(24-ACCW+1){acc[ACCW-1]}}, acc[ACCW-2:0]};
  wire [7:0]  flags = {cfg_accum, 1'b0, 1'b0, 1'b0, sat_st, err, a_ok, b_ok};

  always @* begin
    if (op == OP_DIAG) rdata = (rd_idx == 3'd7) ? 8'h18 : 8'h00;
    else case (rd_idx)
      3'd0: rdata = acc24[7:0];
      3'd1: rdata = acc24[15:8];
      3'd2: rdata = acc24[23:16];
      3'd3: rdata = flags;
      3'd6: rdata = sat_cnt;
      3'd7: rdata = blk_cnt;
      default: rdata = 8'h00;
    endcase
  end

  assign status = {1'b0, sat_st, (a_ok & b_ok), err, done, busy, ~busy};

  wire _unused = &{1'b0, mode, sat_blk};
endmodule
