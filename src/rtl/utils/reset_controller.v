// Power-on and manual reset, in two parts.
//
// Two reset signals are needed, not one. reset_n cannot reset the PLL: holding
// it low long enough for the 250 kHz loop domain to sample it would mean the
// loop domain has no clock during that whole time. So:
//
//   pll_reset  short, PLL only. Released immediately so the PLL starts locking.
//   reset_n    held low for HOLD_CYCLES of the 50 MHz clock, which is long
//              past PLL lock. By the time it releases, the loop clock has been
//              running for a while and the reset has been sampled many times.
//
// The counter runs on MAX10_CLK1_50, straight from the crystal. It is the only
// clock guaranteed to run while the PLL locks.
//
// Not done: the release is not synchronised per domain. It comes off a 50 MHz
// edge, so the loop domain sees it asynchronously and its async-reset
// registers have one recovery/removal window per power-up. A release
// synchroniser per domain is the next step.
//
// No debounce. A bouncing button restarts the counter several times, which
// lengthens the reset rather than shortening it, so it is harmless.
//
//   clk          MAX10_CLK1_50, straight from the crystal.
//   manual_reset KEY[1], active low.
//   pll_reset    Active HIGH, short, for clk_generator only.
//   reset_n      Active LOW, long, for everything else.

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
