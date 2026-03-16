//======================================================================
// @file       tb_duty_cycle_calculator.v
// @brief      Testbench for the duty cycle calculator module.
//             Verifies D = D_ff + D_fb with saturation (0 to ~90%).
//======================================================================
`timescale 1 ns / 1 ns

module tb_duty_cycle_calculator ();

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg         [11:0] duty_cycle_ff;   // ufix12_En12 (feedforward)
  reg  signed [20:0] duty_cycle_fb;   // sfix21_En20 (feedback)
  wire        [11:0] duty_cycle_final; // ufix12

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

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
  duty_cycle_calculator DUT (
    .duty_cycle_ff    (duty_cycle_ff),
    .duty_cycle_fb    (duty_cycle_fb),
    .duty_cycle_final (duty_cycle_final)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  // Saturation limit in old code: 12'b111001100110 = 3686 ≈ 90%

  initial begin
    $display("========================================");
    $display(" Phase 2 — TB 2.4: Duty Cycle Calculator");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Both inputs zero → output zero
    //------------------------------------------------------------------
    duty_cycle_ff = 12'd0;
    duty_cycle_fb = 21'sd0;
    #20;
    $display("  FF=0, FB=0: D=%0d", duty_cycle_final);
    check("Zero inputs → D = 0", duty_cycle_final == 12'd0);

    //------------------------------------------------------------------
    // Test 2: FF = 50%, FB = 0 → D ≈ 50%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1000_0000_0000; // 0.5 in ufix12_En12 = 2048
    duty_cycle_fb = 21'sd0;
    #20;
    $display("  FF=0.5, FB=0: D=%0d (expected ~2048 scaled)", duty_cycle_final);
    check("FF=50%%, FB=0: D > 0", duty_cycle_final > 12'd0);

    //------------------------------------------------------------------
    // Test 3: FF = 50%, FB = -0.4 → D ≈ 10%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1000_0000_0000; // 0.5
    duty_cycle_fb = -21'sd419430;        // -0.4 in sfix21_En20
    #20;
    $display("  FF=0.5, FB=-0.4: D=%0d (should be small)", duty_cycle_final);
    check("FF+FB with negative FB: D < FF only", duty_cycle_final < 12'd2048);

    //------------------------------------------------------------------
    // Test 4: Positive saturation — total > 90%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1111_1111_1111; // ~1.0
    duty_cycle_fb = 21'sd524288;        // +0.5 in sfix21_En20
    #20;
    $display("  Overflow test: D=%0d (max=3686=~90%%)", duty_cycle_final);
    check("Positive saturation: D <= 3686 (90%%)", duty_cycle_final <= 12'd3686);

    //------------------------------------------------------------------
    // Test 5: Negative feedback exceeding FF → D = 0 (clamped)
    //------------------------------------------------------------------
    duty_cycle_ff = 12'd0;
    duty_cycle_fb = -21'sd524288; // -0.5
    #20;
    $display("  Negative sum: D=%0d (should be 0)", duty_cycle_final);
    check("Negative clamp: D = 0", duty_cycle_final == 12'd0);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Duty Cycle Calculator: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
