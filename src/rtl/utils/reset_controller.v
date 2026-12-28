/**
 * @file reset_controller.v
 * @brief Two-stage power-on and manual reset sequencer on the crystal clock.
 * @ingroup utils
 *
 * Releases `pll_reset` after `2**PLL_BITS` cycles so the PLL locks first,
 * while holding `reset_n` low for `2**HOLD_BITS` cycles (1.31 ms = 327 loop
 * cycles at 50 MHz) so every synchronous reset sees it.
 *
 * @param HOLD_BITS     Log2 of system reset length in 50 MHz cycles (default 16).
 * @param PLL_BITS      Log2 of PLL reset length in 50 MHz cycles (default 4).
 * @param clk           50 MHz crystal clock (`MAX10_CLK1_50`).
 * @param manual_reset  Active-low push button (`KEY[1]`; falling-edge triggered).
 * @param pll_reset     Short active-high reset for `clk_generator` only.
 * @param reset_n       Long active-low system reset.
 */

module reset_controller #(
    // System reset length: 2**HOLD_BITS cycles of 50 MHz. 16 bits is 65536
    // cycles, 1.31 ms, which is 327 loop cycles. The MAX 10 PLL locks in tens
    // of microseconds, so this is comfortably past lock.
    //
    // A parameter rather than a localparam so a testbench can shrink it and
    // not spend 1.31 ms of simulation on every reset.
    parameter integer HOLD_BITS = 16,
    // PLL reset length. Short on purpose: the sooner it is released, the
    // sooner the PLL locks.
    parameter integer PLL_BITS  = 4
) (
    input  wire clk         ,
    input  wire manual_reset,
    output wire pll_reset   ,
    output wire reset_n
);

  localparam [HOLD_BITS:0] HOLD_CYCLES = {1'b1, {HOLD_BITS{1'b0}}};
  localparam [HOLD_BITS:0] PLL_CYCLES  = (1 << PLL_BITS);

  // Starts at zero when the FPGA is configured, which is what makes this the
  // power-on reset and not just the button one.
  reg [HOLD_BITS:0] count   = {(HOLD_BITS+1){1'b0}};
  reg               key_dly = 1'b1                 ;

  // The button is active low, so the edge that matters is the falling one:
  // the moment it is pressed.
  wire key_pressed = ~manual_reset & key_dly;

  always @(posedge clk) begin
    key_dly <= manual_reset;
    if (key_pressed) count <= {(HOLD_BITS+1){1'b0}};
    // Counts to the top and stays there. Without the saturation it would wrap
    // and the board would reset itself every 1.3 ms.
    else if (count != HOLD_CYCLES) count <= count + 1'b1;
  end

  assign pll_reset = (count < PLL_CYCLES);
  assign reset_n   = (count == HOLD_CYCLES);

endmodule
