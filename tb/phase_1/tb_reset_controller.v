// Checks that the reset lasts long enough for the slow domain to see it.
//
// The central check is not "the reset falls" but "a 250 kHz clock samples it
// many times": that clock is modelled here and its edges are counted while the
// reset is asserted. A reset that is only a few 50 MHz cycles long is
// invisible to a domain whose period is 4 us, and every synchronous reset
// branch in that domain then becomes dead code.
//
// Two instances. The fast one carries a small HOLD_BITS and is where the
// behaviour is checked, because each reset at the real value costs 1.31 ms of
// simulation. The real one carries the value that goes to the board and serves
// a single check.
//
// The button moves on FALLING edges. Moving it on the rising edge, which is
// the one the DUT samples, is a race between the bench process and the
// module's always block, and the order between them is undefined.

`timescale 1ns / 1ps

module tb_reset_controller ();

  localparam CLK_PERIOD  = 20;      // 50 MHz
  localparam LOOP_PERIOD = 4000;    // 250 kHz, the loop domain

  localparam integer FAST_BITS = 8;              // 256 ciclos, 5,12 us
  localparam integer REAL_BITS = 16;             // the value that goes to the board

  reg  clk = 1'b0;
  reg  key_fast = 1'b1;             // KEY[1] idle, not pressed
  reg  key_real = 1'b1;

  wire pll_fast, rst_n_fast;
  wire pll_real, rst_n_real;

  integer pass = 0, fail = 0;

  task check;
    input [1023:0] name;
    input         cond;
    begin
      if (cond) begin pass = pass + 1; $display("[PASS] %0s", name); end
      else      begin fail = fail + 1; $display("[FAIL]  %0s", name); end
    end
  endtask

  reset_controller #(.HOLD_BITS(FAST_BITS)) DUT_FAST (
      .clk(clk), .manual_reset(key_fast),
      .pll_reset(pll_fast), .reset_n(rst_n_fast)
  );

  reset_controller #(.HOLD_BITS(REAL_BITS)) DUT_REAL (
      .clk(clk), .manual_reset(key_real),
      .pll_reset(pll_real), .reset_n(rst_n_real)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  // The loop domain, to count how often it sees the real instance's reset.
  // Offset by half a period so it does not land on the 50 MHz edge.
  reg loop_clk = 1'b0;
  initial #(LOOP_PERIOD / 2) forever #(LOOP_PERIOD / 2) loop_clk = ~loop_clk;

  integer loop_edges = 0;
  always @(posedge loop_clk) if (!rst_n_real) loop_edges = loop_edges + 1;

  time t_pll, t_sys;

  initial begin
    $timeformat(-9, 0, " ns", 10);   // %0t in nanoseconds, not picoseconds
    $display("========================================");
    $display(" Phase 1.9: Power-on reset");
    $display("========================================");

    //----------------------------------------------------------------
    // As the FPGA is configured, with nobody touching anything.
    //----------------------------------------------------------------
    #1;
    check("at startup the system is in reset", rst_n_fast === 1'b0);
    check("at startup the PLL is in reset", pll_fast === 1'b1);

    //----------------------------------------------------------------
    // The PLL is released first, by a long way.
    //----------------------------------------------------------------
    @(negedge pll_fast);
    t_pll = $time;
    check("the PLL is released promptly so it can lock",
          t_pll < 32 * CLK_PERIOD);
    check("and the system is still in reset when that happens", rst_n_fast === 1'b0);

    @(posedge rst_n_fast);
    t_sys = $time;
    $display("  HOLD_BITS=%0d: PLL released at %0t, system at %0t",
             FAST_BITS, t_pll, t_sys);
    check("the system leaves reset well after the PLL",
          t_sys > t_pll * 8);
    check("and lasts the 2**HOLD_BITS cycles the parameter says",
          (t_sys > ((1 << FAST_BITS) - 1) * CLK_PERIOD) &&
          (t_sys <= (1 << FAST_BITS) * CLK_PERIOD));

    //----------------------------------------------------------------
    // The counter saturates: the reset does not come back on its own.
    //----------------------------------------------------------------
    #((1 << FAST_BITS) * CLK_PERIOD * 3);
    check("the counter saturates: the reset does not repeat on its own",
          rst_n_fast === 1'b1);

    //----------------------------------------------------------------
    // The button. It moves on the falling edge, not the rising one.
    //----------------------------------------------------------------
    @(negedge clk);
    key_fast = 1'b0;                 // KEY[1] is active low: press
    @(posedge clk);                  // the DUT sees it here
    #1;
    check("pressing KEY[1] puts the system back in reset",
          rst_n_fast === 1'b0);
    check("and it resets the PLL too", pll_fast === 1'b1);

    @(negedge clk);
    key_fast = 1'b1;                 // releasing must not shorten anything
    @(posedge rst_n_fast);
    check("a manual reset lasts as long as the power-on one",
          ($time - t_sys) > (1 << FAST_BITS) * CLK_PERIOD);

    //----------------------------------------------------------------
    // And the thing all of this exists to check, on the real instance.
    //----------------------------------------------------------------
    @(posedge rst_n_real);
    $display("  HOLD_BITS=%0d: the 250 kHz domain saw the reset on %0d edges",
             REAL_BITS, loop_edges);
    check("the slow domain samples the reset hundreds of times",
          loop_edges > 100);

    $display("========================================");
    $display(" Power-on reset: %0d/%0d PASSED", pass, pass + fail);
    if (fail == 0) $display(" ALL TESTS PASSED");
    else           $display(" *** %0d FAILED ***", fail);
    $display("========================================");
    $stop;
  end

endmodule
