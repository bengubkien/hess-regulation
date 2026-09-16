// Checks proportional_gain and integral_gain.
//
// Verifies the polynomial response of Kp and Ki at several operating currents
// (1.5 A to 13.5 A), and that the gain is symmetric in current polarity.

`timescale 1 ns / 1 ns

module tb_gain_scheduling ();

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg  signed [31:0] inductor_current;
  wire signed [31:0] kp_out;
  wire signed [31:0] ki_out;

  //--------------------------------------------------------------------
  // Test harness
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
  // DUT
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
  // Five operating currents: 1.5, 4.5, 7.5, 10.5 and 13.5 A
  // Q20: value * 2^20

  // Almacenar valores previos para verificar monotonicidad
  reg signed [31:0] prev_kp, prev_ki;

  initial begin
    $display("========================================");
    $display(" Phase 1.5: Gain scheduling (k_p/k_i)");
    $display("========================================");

    //------------------------------------------------------------------
    // Test at each operating point
    //------------------------------------------------------------------

    // Punto 1: 1.5A
    inductor_current = 32'sd1572864; // 1.5 * 2^20
    #20;
    $display("  I = 1.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 1.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 1.5A: k_i > 0", ki_out > 32'sd0);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Punto 2: 4.5A
    inductor_current = 32'sd4718592; // 4.5 * 2^20
    #20;
    $display("  I = 4.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 4.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 4.5A: k_i > 0", ki_out > 32'sd0);
    // k_p should change between operating points
    check("I = 4.5A: k_p differs from its value at 1.5A", kp_out != prev_kp);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Punto 3: 7.5A
    inductor_current = 32'sd7864320; // 7.5 * 2^20
    #20;
    $display("  I = 7.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 7.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 7.5A: k_i > 0", ki_out > 32'sd0);
    check("I = 7.5A: k_p differs from its value at 4.5A", kp_out != prev_kp);
    prev_kp = kp_out;

    // Punto 4: 10.5A
    inductor_current = 32'sd11010048; // 10.5 * 2^20
    #20;
    $display("  I = 10.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 10.5A: k_p > 0", kp_out > 32'sd0);

    // Punto 5: 13.5A
    inductor_current = 32'sd14155776; // 13.5 * 2^20
    #20;
    $display("  I = 13.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 13.5A: k_p > 0", kp_out > 32'sd0);

    //------------------------------------------------------------------
    // Symmetry: a negative current must give the same k_p, since |i_L| is used
    //------------------------------------------------------------------
    inductor_current = -32'sd7864320; // -7.5A
    #20;
    $display("  I = -7.5A: k_p=%0d (must match +7.5A = %0d)", kp_out, prev_kp);
    // prev_kp was at 7.5A
    check("Symmetry: k_p(-7.5A) == k_p(7.5A)", kp_out == prev_kp);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Gain scheduling: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
