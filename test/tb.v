`default_nettype none
`timescale 1ns / 1ps

/* Testbench wrapper for CCEN 621/785 Project 3 (BFP dot-product engine).
   Models the host side of the bidirectional uio bus: the host drives
   host_data only when host_drive = 1; the ASIC drives when uio_oe = 1.
   Any cycle where both drive is latched into `contention` (checked by cocotb).
*/
module tb ();

  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] host_data;
  reg       host_drive;
  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  reg        contention;

`ifdef GL_TEST
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  // Pad-level resolution of the bidirectional bus (per bit)
  genvar k;
  generate
    for (k = 0; k < 8; k = k + 1) begin : g_bus
      assign uio_in[k] = uio_oe[k] ? uio_out[k] : (host_drive ? host_data[k] : 1'b0);
    end
  endgenerate

  initial contention = 1'b0;
  always @(posedge clk) if (host_drive && (|uio_oe)) contention <= 1'b1;

  tt_um_lameyaaldhaheri_bfp user_project (
`ifdef GL_TEST
      .VPWR(VPWR),
      .VGND(VGND),
`endif
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
