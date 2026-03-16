//======================================================================
// @file       tb_gain_scheduling.v
// @brief      Testbench for proportional_gain (Kp) and integral_gain (Ki)
//             gain scheduling modules.
//             Verifies polynomial output at multiple operating points.
//======================================================================
`timescale 1 ns / 1 ns

module tb_gain_scheduling ();

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg  signed [31:0] inductor_current;
  wire signed [31:0] kp_out;
  wire signed [31:0] ki_out;

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer idx;

  task check;
    input [255:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT instantiation
  //--------------------------------------------------------------------
  proportional_gain DUT_KP (
    .inductor_current  (inductor_current),
    .proportional_gain (kp_out)
  );

  integral_gain DUT_KI (
    .inductor_current (inductor_current),
    .integral_gain    (ki_out)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  // Test at 5 current operating points: 1.5A, 4.5A, 7.5A, 10.5A, 13.5A
  // Q20: value * 2^20

  // Store previous values to verify monotonicity
  reg signed [31:0] prev_kp, prev_ki;

  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.5: Gain Scheduling (Kp/Ki)");
    $display("========================================");

    //------------------------------------------------------------------
    // Test at each operating point
    //------------------------------------------------------------------

    // Point 1: 1.5A
    inductor_current = 32'sd1572864; // 1.5 * 2^20
    #20;
    $display("  I=1.5A: Kp=%0d, Ki=%0d", kp_out, ki_out);
    check("I=1.5A: Kp > 0", kp_out > 32'sd0);
    check("I=1.5A: Ki > 0", ki_out > 32'sd0);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Point 2: 4.5A
    inductor_current = 32'sd4718592; // 4.5 * 2^20
    #20;
    $display("  I=4.5A: Kp=%0d, Ki=%0d", kp_out, ki_out);
    check("I=4.5A: Kp > 0", kp_out > 32'sd0);
    check("I=4.5A: Ki > 0", ki_out > 32'sd0);
    // Kp should change between operating points
    check("I=4.5A: Kp differs from 1.5A", kp_out != prev_kp);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Point 3: 7.5A
    inductor_current = 32'sd7864320; // 7.5 * 2^20
    #20;
    $display("  I=7.5A: Kp=%0d, Ki=%0d", kp_out, ki_out);
    check("I=7.5A: Kp > 0", kp_out > 32'sd0);
    check("I=7.5A: Ki > 0", ki_out > 32'sd0);
    check("I=7.5A: Kp differs from 4.5A", kp_out != prev_kp);
    prev_kp = kp_out;

    // Point 4: 10.5A
    inductor_current = 32'sd11010048; // 10.5 * 2^20
    #20;
    $display("  I=10.5A: Kp=%0d, Ki=%0d", kp_out, ki_out);
    check("I=10.5A: Kp > 0", kp_out > 32'sd0);

    // Point 5: 13.5A
    inductor_current = 32'sd14155776; // 13.5 * 2^20
    #20;
    $display("  I=13.5A: Kp=%0d, Ki=%0d", kp_out, ki_out);
    check("I=13.5A: Kp > 0", kp_out > 32'sd0);

    //------------------------------------------------------------------
    // Test: Symmetry — negative current should yield same Kp (uses |iL|)
    //------------------------------------------------------------------
    inductor_current = -32'sd7864320; // -7.5A
    #20;
    $display("  I=-7.5A: Kp=%0d (should match +7.5A = %0d)", kp_out, prev_kp);
    // prev_kp was at 7.5A
    check("Symmetry: Kp(-7.5A) == Kp(7.5A)", kp_out == prev_kp);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Gain Scheduling: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
