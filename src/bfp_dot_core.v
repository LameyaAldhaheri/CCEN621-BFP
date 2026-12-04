/*
 * CCEN 621/785 Project 3 - Block-Floating-Point Dot-Product Engine
 * bfp_dot_core.v : protocol-independent BFP core (no Tiny Tapeout pins here)
 *
 * Number format
 *   A vector block is one shared exponent byte E (signed, EW=5 -> -16..15)
 *   followed by N signed 8-bit mantissa bytes m_i.  Value_i = m_i * 2^E.
 *   On load each mantissa is quantized to Q bits (Q = 8/6/4 chosen per block by
 *   ui_in[4:3]) with round-to-nearest-even and saturation; the stored effective
 *   exponent becomes E + (8 - Q).
 *
 * Datapath
 *   MUL    : P = sum_i qa_i * qb_i   (exact integer, LANES products per cycle)
 *            ep = ea + eb
 *   ALIGN  : bring P to the accumulator exponent eacc (1 bit per cycle,
 *            guard/sticky kept so the final result is exactly RNE)
 *   ADD    : fixed-point accumulation acc += P_aligned (ACCW bits)
 *   RENORM : adaptive exponent tracker (novel element, see below)
 *   OUT    : normalize acc to a 16-bit signed mantissa + shared exponent (RNE)
 *
 * Adaptive exponent tracker (cfg_adapt = 1)
 *   - overflow statistic : if P cannot be aligned without losing MSBs, or the
 *     sum overflows ACCW, the accumulator is shifted right and eacc is raised
 *     instead of saturating (ovf_cnt counts such blocks).
 *   - underflow statistic: if aligning P discarded nonzero LSBs (inexact), the
 *     accumulator is shifted left (lossless) while it has more than GUARD
 *     redundant sign bits, lowering eacc so later small blocks keep precision
 *     (unf_cnt counts such blocks).
 *   With cfg_adapt = 0 the exponent is frozen by the first block and all
 *   overflows saturate (sat_cnt) - an in-silicon ablation of the novel element.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module bfp_dot_core #(
    parameter integer N     = 8,   // vector length (4 or 8)
    parameter integer MW    = 8,   // stored mantissa width (4, 6 or 8)
    parameter integer ACCW  = 24,  // accumulator width (16 or 24)
    parameter integer LANES = 8,   // multipliers instantiated (N or N/2)
    parameter integer GUARD = 2    // headroom bits kept by underflow renormalization
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       stb,     // one-cycle byte strobe (already synchronized)
    input  wire [2:0] op,
    input  wire [1:0] mode,
    input  wire       start,
    input  wire       last,
    input  wire [7:0] din,
    output wire [6:0] status,
    output reg  [7:0] rdata
);

  // ---------------------------------------------------------------- constants
  localparam integer NB   = (N > 1) ? $clog2(N) : 1;
  localparam integer PW   = 2 * MW + NB;          // exact dot-product width
  localparam integer NCH  = N / LANES;            // MUL cycles per block
  localparam integer CW   = (NCH > 1) ? $clog2(NCH) : 1;
  localparam integer OUTW = 16;
  localparam [3:0]   N4   = N[3:0];
  localparam [3:0]   MW4  = MW[3:0];
  localparam [CW-1:0] LASTCH = NCH[CW-1:0] - 1'b1;
  localparam [NB-1:0] LASTEL = N[NB-1:0] - 1'b1;

  localparam [2:0] OP_CFG = 3'd1, OP_LDA = 3'd2, OP_LDB = 3'd3,
                   OP_EXE = 3'd4, OP_RD  = 3'd5, OP_CLR = 3'd6, OP_DIAG = 3'd7;

  localparam [2:0] S_IDLE = 3'd0, S_MUL = 3'd1, S_ALIGN = 3'd2, S_ADD = 3'd3,
                   S_RENORM = 3'd4, S_OUT = 3'd5, S_OUTRND = 3'd6;


  localparam signed [ACCW-1:0] ACC_MAX = {1'b0, {(ACCW-1){1'b1}}};
  localparam signed [ACCW-1:0] ACC_MIN = {1'b1, {(ACCW-1){1'b0}}};

  // Feasibility (checked by scripts/synth_sweep.py, not elaborated here):
  //   PW = 2*MW + log2(N) must be <= ACCW-1, N % LANES == 0, 16 <= ACCW <= 24.
  //   e.g. MW=8, N=8, ACCW=16 is rejected (19-bit products do not fit).

  // ---------------------------------------------------------------- state
  reg [2:0]               st;
  reg                     cfg_adapt, cfg_accum;

  reg [N*MW-1:0]          a_flat, b_flat;
  reg signed [7:0]        a_exp, b_exp;
  reg                     a_ok, b_ok;
  reg                     ld_act, ld_vec;     // ld_vec: 0 = A, 1 = B
  reg [1:0]               ld_md;
  reg [NB-1:0]            ld_cnt;

  reg signed [ACCW-1:0]   acc;
  reg signed [7:0]        eacc;               // saturates at -128 / +127
  reg                     acc_valid;

  reg signed [ACCW-1:0]   p_reg;              // working register (MUL/ALIGN/OUT)
  reg signed [9:0]        ep_reg;
  reg                     g_b, s_b;           // guard / sticky for RNE
  reg [CW-1:0]            mul_idx;
  reg                     unf_blk, ovf_blk, sat_blk, ren_blk;

  reg                     done;
  reg [3:0]               ovf_cnt, unf_cnt;   // 4-bit saturating statistics
  reg [7:0]               sat_cnt;
  reg                     err, sat_st, adp_st;
  reg [2:0]               rd_idx;

  wire busy = (st != S_IDLE);

  // ---------------------------------------------------------------- helpers
  // Precision mode -> quantization shift (8-Q). mode 3 is reserved.
  function [2:0] mode_shift;
    input [1:0] md;
    case (md)
      2'd0:    mode_shift = 3'd0;  // Q = 8
      2'd1:    mode_shift = 3'd2;  // Q = 6
      2'd2:    mode_shift = 3'd4;  // Q = 4
      default: mode_shift = 3'd0;
    endcase
  endfunction

  function mode_ok;
    input [1:0] md;
    mode_ok = (md != 2'd3) && ((4'd8 - {1'b0, mode_shift(md)}) <= MW4);
  endfunction

  // Quantize an 8-bit signed mantissa to Q bits: RNE, then saturate.
  function [MW-1:0] quant;
    input [7:0] m;
    input [1:0] md;
    reg signed [8:0] r;
    reg              g, s;
    begin
      case (md)
        2'd1: begin
          g = m[1]; s = m[0];
          r = $signed({m[7], m}) >>> 2;
          r = r + {8'd0, (g & (s | r[0]))};
          if (r > 9'sd31) r = 9'sd31;
        end
        2'd2: begin
          g = m[3]; s = |m[2:0];
          r = $signed({m[7], m}) >>> 4;
          r = r + {8'd0, (g & (s | r[0]))};
          if (r > 9'sd7) r = 9'sd7;
        end
        default: r = $signed({m[7], m});
      endcase
      quant = r[MW-1:0];
    end
  endfunction

  // Partial dot product of one chunk of LANES elements (signed, exact).
  // Each product is formed at its natural 2*MW width and only then
  // sign-extended: writing a*b inside the PW-wide sum would make Verilog
  // extend the operands first and Yosys would build a PW x PW multiplier.
  wire signed [2*MW-1:0] prod [0:LANES-1];
  genvar gl;
  generate
    for (gl = 0; gl < LANES; gl = gl + 1) begin : g_mul
      wire signed [MW-1:0] opa = a_flat[(mul_idx*LANES + gl)*MW +: MW];
      wire signed [MW-1:0] opb = b_flat[(mul_idx*LANES + gl)*MW +: MW];
      assign prod[gl] = opa * opb;
    end
  endgenerate
  reg signed [PW-1:0] chunk_sum;
  integer j;
  always @* begin
    chunk_sum = {PW{1'b0}};
    for (j = 0; j < LANES; j = j + 1)
      chunk_sum = chunk_sum + {{(PW-2*MW){prod[j][2*MW-1]}}, prod[j]};
  end

  // Alignment distance and convenience terms
  wire signed [10:0] d      = $signed({ep_reg[9], ep_reg}) - $signed({{3{eacc[7]}}, eacc});
  // shared +/-1 steppers (one adder per exponent register instead of two)
  wire               ep_dn     = (st == S_ALIGN);          // ALIGN only decrements for d>0
  wire signed [9:0]  ep_step   = ep_reg + (ep_dn && !d[10] ? 10'h3FF : 10'h001);
  wire               eacc_dn   = (st == S_RENORM);
  wire signed [7:0]  eacc_step = eacc + (eacc_dn ? 8'hFF : 8'h01);
  wire               eacc_top  = (eacc == 8'sd127);
  wire               eacc_bot  = (eacc == -8'sd128);
  wire signed [9:0]  eacc10    = {{2{eacc[7]}}, eacc};
  wire               p_hr   = (p_reg[ACCW-1] == p_reg[ACCW-2]);         // >=1 spare sign bit
  wire               p_rnd  = g_b & (s_b | p_reg[0]);
  wire signed [ACCW:0] sum  = $signed({acc[ACCW-1], acc}) + $signed({p_reg[ACCW-1], p_reg});
  wire               sum_ov = sum[ACCW] ^ sum[ACCW-1];
  wire signed [ACCW-1:0] sum_half = sum[ACCW:1] + {{(ACCW-1){1'b0}}, (sum[0] & sum[1])};
  // note: keep the arithmetic shift in its own signed wire - mixing it with an
  // unsigned term in one expression would turn >>> into a logical shift.
  wire signed [ACCW-1:0] acc_sh   = acc >>> 1;
  wire signed [ACCW-1:0] acc_half = acc_sh + {{(ACCW-1){1'b0}}, (acc[0] & acc[1])};

  wire [GUARD+1:0]   acc_top = acc[ACCW-1 -: GUARD+2];
  wire               acc_spare = (&acc_top) | ~(|acc_top);           // > GUARD spare bits

  wire fit16;
  generate
    if (ACCW > OUTW) begin : g_fit
      wire [ACCW-OUTW:0] top = p_reg[ACCW-1 : OUTW-1];
      assign fit16 = (&top) | ~(|top);
    end else begin : g_fit_triv
      assign fit16 = 1'b1;
    end
  endgenerate

  wire out_sat = !ep_reg[9] && (ep_reg[8] | ep_reg[7]);   // ep_reg > 127
  wire [MW-1:0] q_din = quant(din, ld_md);

  wire [2:0] ld_sh = mode_shift(mode);
  wire signed [7:0] din_s = din;
  wire e_ok = (din_s >= -8'sd16) && (din_s <= 8'sd15);   // EW = 5

  // ---------------------------------------------------------------- main FSM
  always @(posedge clk) begin
    if (!rst_n) begin
      st <= S_IDLE;
      cfg_adapt <= 1'b1;  cfg_accum <= 1'b0;
      // a_flat/b_flat/a_exp/b_exp are data storage: no reset (qualified by a_ok/b_ok)
      a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0; ld_vec <= 1'b0; ld_md <= 2'd0; ld_cnt <= 0;
      acc <= 0; eacc <= 0; acc_valid <= 1'b0;
      p_reg <= 0; ep_reg <= 0; g_b <= 1'b0; s_b <= 1'b0; mul_idx <= 0;
      unf_blk <= 1'b0; ovf_blk <= 1'b0; sat_blk <= 1'b0; ren_blk <= 1'b0;
      done <= 1'b0;
      ovf_cnt <= 0; unf_cnt <= 0; sat_cnt <= 0;
      err <= 1'b0; sat_st <= 1'b0; adp_st <= 1'b0;
      rd_idx <= 3'd0;
    end else begin
      // ------------------------------------------------ execution pipeline
      case (st)
        S_MUL: begin
          p_reg   <= p_reg + {{(ACCW-PW){chunk_sum[PW-1]}}, chunk_sum};
          mul_idx <= mul_idx + 1'b1;
          if (mul_idx == LASTCH) st <= S_ALIGN;
        end

        S_ALIGN: begin
          if (!acc_valid || acc == 0) begin
            // first block (or empty accumulator): adopt P and its exponent
            acc <= p_reg; eacc <= ep_reg[7:0]; acc_valid <= 1'b1;
            st  <= S_OUT;                         // p_reg/ep_reg already hold acc
          end else if (d == 0) begin
            p_reg   <= p_reg + {{(ACCW-1){1'b0}}, p_rnd};
            unf_blk <= unf_blk | g_b | s_b;
            g_b <= 1'b0; s_b <= 1'b0;
            st  <= S_ADD;
          end else if (d < 0) begin
            if (d < -11'sd25) begin             // more than ACCW+1 (<=25) bits              // |P| / 2^-d < 1/8 -> rounds to 0
              unf_blk <= unf_blk | g_b | s_b | (p_reg != 0);
              p_reg <= 0; g_b <= 1'b0; s_b <= 1'b0; ep_reg <= eacc10;
            end else begin
              s_b <= s_b | g_b; g_b <= p_reg[0];
              p_reg <= p_reg >>> 1; ep_reg <= ep_step;
            end
          end else begin                          // d > 0
            if (p_hr) begin                       // lossless left shift of P
              p_reg <= p_reg <<< 1; ep_reg <= ep_step;
            end else if (cfg_adapt && !eacc_top) begin
              acc <= acc_half; eacc <= eacc_step; ovf_blk <= 1'b1;   // raise exponent
            end else begin
              p_reg <= p_reg[ACCW-1] ? ACC_MIN : ACC_MAX;               // saturate
              ep_reg <= eacc10; sat_blk <= 1'b1;
            end
          end
        end

        S_ADD: begin
          if (!sum_ov) begin
            acc <= sum[ACCW-1:0];
          end else if (cfg_adapt && !eacc_top) begin
            acc <= sum_half; eacc <= eacc_step; ovf_blk <= 1'b1;
          end else begin
            acc <= sum[ACCW] ? ACC_MIN : ACC_MAX; sat_blk <= 1'b1;
          end
          st <= S_RENORM;
        end

        S_RENORM: begin
          if (cfg_adapt && unf_blk && acc != 0 && acc_spare && !eacc_bot) begin
            acc <= acc <<< 1; eacc <= eacc_step; ren_blk <= 1'b1;
          end else begin
            p_reg <= acc; ep_reg <= eacc10; g_b <= 1'b0; s_b <= 1'b0;
            st <= S_OUT;
          end
        end

        S_OUT: begin
          if (!fit16) begin
            s_b <= s_b | g_b; g_b <= p_reg[0];
            p_reg <= p_reg >>> 1; ep_reg <= ep_step;
          end else begin
            p_reg <= p_reg + {{(ACCW-1){1'b0}}, p_rnd};
            g_b <= 1'b0; s_b <= 1'b0;
            st <= S_OUTRND;
          end
        end

        S_OUTRND: begin
          if (!fit16) begin                       // rounding carried out of 16 bits
            p_reg <= p_reg >>> 1; ep_reg <= ep_step;
          end else begin
            // the final result stays in p_reg/ep_reg until the next EXEC
            if (p_reg == 0) begin
              ep_reg <= 10'sd0;
            end else if (out_sat) begin
              p_reg <= p_reg[ACCW-1] ? {{(ACCW-15){1'b1}}, 15'd0} : {{(ACCW-15){1'b0}}, {15{1'b1}}};
              ep_reg <= 10'sd127;
            end
            done    <= 1'b1;
            ovf_cnt <= (&ovf_cnt) ? ovf_cnt : ovf_cnt + {3'd0, ovf_blk};
            unf_cnt <= (&unf_cnt) ? unf_cnt : unf_cnt + {3'd0, unf_blk};
            sat_cnt <= (sat_cnt == 8'hFF) ? sat_cnt : sat_cnt + {7'd0, (sat_blk | out_sat)};
            sat_st  <= sat_st | sat_blk | out_sat;
            adp_st  <= adp_st | ovf_blk | ren_blk;
            st <= S_IDLE;
          end
        end

        default: st <= S_IDLE;
      endcase

      // ------------------------------------------------ host byte commands
      // Placed after the FSM so CLEAR overrides it (last nonblocking write wins).
      if (stb) begin
        case (op)
          OP_CFG: begin
            if (busy) err <= 1'b1;
            else begin cfg_adapt <= din[0]; cfg_accum <= din[1]; end
          end

          OP_LDA, OP_LDB: begin
            if (busy) begin
              err <= 1'b1;
            end else if (start) begin
              if (!e_ok || !mode_ok(mode)) begin
                err <= 1'b1; ld_act <= 1'b0;
                if (op == OP_LDB) b_ok <= 1'b0; else a_ok <= 1'b0;
              end else begin
                ld_act <= 1'b1; ld_vec <= (op == OP_LDB); ld_md <= mode; ld_cnt <= 0;
                if (op == OP_LDB) b_ok <= 1'b0; else a_ok <= 1'b0;
              end
            end else if (!ld_act || (ld_vec != (op == OP_LDB))) begin
              err <= 1'b1; ld_act <= 1'b0;        // mantissa without header / wrong vector
            end else begin
              if (ld_cnt == LASTEL) begin
                ld_act <= 1'b0;
                if (last) begin if (ld_vec) b_ok <= 1'b1; else a_ok <= 1'b1; end
                else err <= 1'b1;                 // final byte must carry LAST
              end else if (last) begin
                ld_act <= 1'b0; err <= 1'b1;      // LAST too early
              end else begin
                ld_cnt <= ld_cnt + 1'b1;
              end
            end
          end

          OP_EXE: begin
            if (busy || !a_ok || !b_ok) err <= 1'b1;
            else begin
              st <= S_MUL; mul_idx <= 0; p_reg <= 0;
              ep_reg <= $signed({{2{a_exp[7]}}, a_exp}) + $signed({{2{b_exp[7]}}, b_exp});
              g_b <= 1'b0; s_b <= 1'b0;
              unf_blk <= 1'b0; ovf_blk <= 1'b0; sat_blk <= 1'b0; ren_blk <= 1'b0;
              done <= 1'b0;
              if (!cfg_accum) acc_valid <= 1'b0;
            end
          end

          OP_RD, OP_DIAG: rd_idx <= start ? 3'd0 : rd_idx + 1'b1;

          OP_CLR: begin                           // also aborts a running block
            st <= S_IDLE; acc <= 0; eacc <= 0; acc_valid <= 1'b0;
            a_ok <= 1'b0; b_ok <= 1'b0; ld_act <= 1'b0;
            p_reg <= 0; ep_reg <= 0; done <= 1'b0;
            ovf_cnt <= 0; unf_cnt <= 0; sat_cnt <= 0;
            err <= 1'b0; sat_st <= 1'b0; adp_st <= 1'b0;
          end

          default: ;                              // NOP
        endcase
      end
    end
  end

  // ---------------------------------------------------------------- operand storage
  // Written in a separate, reset-free process: these flops never need a reset
  // value because a_ok/b_ok qualify their use (saves one gate per bit).
  wire wr_hdr = stb && !busy && start && e_ok && mode_ok(mode) && (op == OP_LDA || op == OP_LDB);
  wire wr_man = stb && !busy && !start && ld_act && (op == OP_LDA || op == OP_LDB)
                && (ld_vec == (op == OP_LDB));
  always @(posedge clk) begin
    if (wr_hdr) begin
      if (op == OP_LDB) b_exp <= din_s + $signed({5'd0, ld_sh});
      else              a_exp <= din_s + $signed({5'd0, ld_sh});
    end
    if (wr_man) begin
      if (ld_vec) b_flat[ld_cnt*MW +: MW] <= q_din;
      else        a_flat[ld_cnt*MW +: MW] <= q_din;
    end
  end

  // ---------------------------------------------------------------- readback
  wire [23:0] acc24 = {{(24-ACCW+1){acc[ACCW-1]}}, acc[ACCW-2:0]};
  wire [7:0]  info  = {N4, MW4};
  wire [7:0]  flags = {cfg_accum, cfg_adapt, acc_valid, adp_st, sat_st, err, a_ok, b_ok};

  always @* begin
    if (op == OP_DIAG) begin
      case (rd_idx)
        3'd0: rdata = acc24[7:0];
        3'd1: rdata = acc24[15:8];
        3'd2: rdata = acc24[23:16];
        3'd3: rdata = eacc[7:0];
        3'd6: rdata = info;
        3'd7: rdata = 8'hBF;                      // design ID: BFP engine
        default: rdata = 8'h00;
      endcase
    end else begin
      case (rd_idx)
        3'd0: rdata = p_reg[7:0];         // result mantissa (valid when done=1)
        3'd1: rdata = p_reg[15:8];
        3'd2: rdata = ep_reg[7:0];        // shared result exponent
        3'd3: rdata = flags;
        3'd4: rdata = {4'd0, ovf_cnt};
        3'd5: rdata = {4'd0, unf_cnt};
        3'd6: rdata = sat_cnt;
        default: rdata = 8'h00;
      endcase
    end
  end

  assign status = {adp_st, sat_st, (a_ok & b_ok), err, done, busy, ~busy};


endmodule
