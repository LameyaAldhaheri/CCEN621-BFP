/*
 * CCEN 621/785 Project 3 - Block-Floating-Point Dot-Product Engine
 * Tiny Tapeout GF180 top-level wrapper.
 *
 * Top module name = tt_um_<github username>_bfp (must match info.yaml and test/tb.v).
 *
 * Pin map (documented in docs/info.md and info.yaml)
 *   ui_in[7:5]  opcode  0 NOP 1 CFG 2 LOAD_A 3 LOAD_B 4 EXEC 5 READ 6 CLEAR 7 DIAG
 *   ui_in[4:3]  precision mode for LOAD: 0 = 8-bit, 1 = 6-bit, 2 = 4-bit mantissa
 *   ui_in[2]    START (first byte of a packet / reset read index)
 *   ui_in[1]    LAST  (final byte of a packet)
 *   ui_in[0]    VALID (a byte is taken on each rising edge)
 *   uio[7:0]    host -> ASIC data when uio_oe = 0x00, ASIC -> host when 0xFF
 *   uo_out[0]   ready      uo_out[1] busy     uo_out[2] done    uo_out[3] error
 *   uo_out[4]   A&B loaded uo_out[5] saturated uo_out[6] exponent adapted
 *   uo_out[7]   bus_oe (1 = ASIC is driving uio; host must not drive)
 *
 * Bus turnaround: uio_oe rises TURN clock cycles (after synchronization) once
 * READ/DIAG is selected and falls one cycle after another opcode is seen.
 * The host waits for uo_out[7] to change before sampling / driving uio.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module tt_um_lameyaaldhaheri_bfp (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
  // ---------------- build-time configuration (Lab 4 sweep knobs) ----------
  // Default = full 8-bit engine on a 1x2 GF180 tile (~0.62 of 112,783 um^2,
  // docs/synth_sweep.csv). The testbench reads these values from this file.
`ifdef BASELINE_INT8
  localparam [0:0]   USE_BASELINE = 1'b1;   // INT8 fixed-point baseline build
`else
  localparam [0:0]   USE_BASELINE = 1'b0;   // BFP engine (default / tapeout build)
`endif
`ifdef BASELINE_FP8
  localparam [0:0]   USE_FP8 = 1'b1;        // FP8 E4M3 baseline build
`else
  localparam [0:0]   USE_FP8 = 1'b0;
`endif
  localparam integer N     = 8;
  localparam integer MW    = 8;
  localparam integer ACCW  = 24;
  localparam integer LANES = 1;
  localparam integer TURN  = 2;          // bus turnaround cycles
  localparam integer ACCW_BL = 24;       // INT8 baseline needs 16+log2(N)+1 bits
  localparam integer ACCW_FP8 = 44;      // FP8 Kulisch accumulator, LSB = 2^-18

  // ---------------- input synchronizers (host is asynchronous) ------------
  // Only ui_in is synchronized: uio data is set up before VALID rises and held
  // until after it falls, so it is stable whenever the synchronized strobe fires.
  reg [7:0] ui_s1, ui_s2;
  reg       valid_q;
  always @(posedge clk) begin
    if (!rst_n) begin
      ui_s1 <= 8'd0; ui_s2 <= 8'd0; valid_q <= 1'b0;
    end else begin
      ui_s1  <= ui_in;  ui_s2  <= ui_s1;
      valid_q <= ui_s2[0];
    end
  end

  wire [2:0] op    = ui_s2[7:5];
  wire [1:0] mode  = ui_s2[4:3];
  wire       start = ui_s2[2];
  wire       last  = ui_s2[1];
  wire       stb   = ui_s2[0] & ~valid_q;       // rising edge of VALID

  // ---------------- core ---------------------------------------------------
  wire [6:0] core_status;
  wire [7:0] core_rdata;

  generate
    if (USE_FP8) begin : g_core
      fp8_dot_core #(.N(N), .ACCW(ACCW_FP8), .LANES(LANES)) u_core (
          .clk(clk), .rst_n(rst_n), .stb(stb), .op(op), .mode(mode),
          .start(start), .last(last), .din(uio_in),
          .status(core_status), .rdata(core_rdata));
    end else if (USE_BASELINE) begin : g_core
      int8_dot_core #(.N(N), .ACCW(ACCW_BL), .LANES(LANES)) u_core (
          .clk(clk), .rst_n(rst_n), .stb(stb), .op(op), .mode(mode),
          .start(start), .last(last), .din(uio_in),
          .status(core_status), .rdata(core_rdata));
    end else begin : g_core
      bfp_dot_core #(.N(N), .MW(MW), .ACCW(ACCW), .LANES(LANES)) u_core (
          .clk(clk), .rst_n(rst_n), .stb(stb), .op(op), .mode(mode),
          .start(start), .last(last), .din(uio_in),
          .status(core_status), .rdata(core_rdata));
    end
  endgenerate

  // ---------------- bidirectional bus control with turnaround -------------
  wire rd_sel = (op == 3'd5) || (op == 3'd7);
  reg [1:0] ta_cnt;
  reg       bus_oe;
  always @(posedge clk) begin
    if (!rst_n) begin
      ta_cnt <= 2'd0; bus_oe <= 1'b0;
    end else begin
      if (!rd_sel) begin
        ta_cnt <= 2'd0; bus_oe <= 1'b0;
      end else if (ta_cnt != TURN[1:0]) begin
        ta_cnt <= ta_cnt + 1'b1;
      end else begin
        bus_oe <= 1'b1;
      end
    end
  end

  assign uio_out = bus_oe ? core_rdata : 8'd0;   // core_rdata is a mux of flops
  assign uio_oe  = {8{bus_oe}};
  assign uo_out  = {bus_oe, core_status};

  wire _unused = &{ena, 1'b0};
endmodule
