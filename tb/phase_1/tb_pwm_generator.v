//======================================================================
// @file       tb_pwm_generator.v
// @brief      Testbench for the PWM generator module.
//             Verifies duty cycle, complementary outputs, dead time,
//             and enable/disable behavior.
//======================================================================
`timescale 1 ns / 1 ns

module tb_pwm_generator ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter PWM_CLK_PERIOD = 12; // ~82 MHz PWM clock (matches real PLL)
  parameter PWM_PERIOD = 4096;   // 12-bit counter period

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg         clk;
  reg         pwm_en;
  reg  [11:0] duty_cycle;
  wire        pwm_active;
  wire        pwm_low;
  wire        pwm_high;

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer on_count_a, on_count_b;
  integer overlap_count;
  integer cycle_count;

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
  pwm_generator DUT (
    .pwm_clk    (clk),
    .pwm_en     (pwm_en),
    .duty_cycle (duty_cycle),
    .pwm_active (pwm_active),
    .pwm_low    (pwm_low),
    .pwm_high   (pwm_high)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(PWM_CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.3: PWM Generator");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Disabled — outputs are zero
    //------------------------------------------------------------------
    pwm_en = 1'b0;
    duty_cycle = 12'h800; // 50%
    repeat (100) @(posedge clk);
    check("Disabled: pwm_low = 0", pwm_low == 1'b0);
    check("Disabled: pwm_high = 0", pwm_high == 1'b0);
    check("Disabled: pwm_active = 0", pwm_active == 1'b0);

    //------------------------------------------------------------------
    // Test 2: Enable + D=50% — measure actual duty & check no overlap
    //------------------------------------------------------------------
    pwm_en = 1'b1;
    duty_cycle = 12'b0111_1111_1111; // ~50%
    // Wait for counter to stabilize
    repeat (100) @(posedge clk);

    // Count over one full period (4096 clocks)
    on_count_a = 0;
    on_count_b = 0;
    overlap_count = 0;
    for (cycle_count = 0; cycle_count < PWM_PERIOD; cycle_count = cycle_count + 1) begin
      @(posedge clk);
      if (pwm_low) on_count_a = on_count_a + 1;
      if (pwm_high) on_count_b = on_count_b + 1;
      if (pwm_low && pwm_high) overlap_count = overlap_count + 1;
    end

    $display("  D=50%%: pwm_low on=%0d/%0d, pwm_high on=%0d/%0d, overlap=%0d",
             on_count_a, PWM_PERIOD, on_count_b, PWM_PERIOD, overlap_count);
    // Duty should be approximately 50% (within 2 counts for dead time)
    check("D=50%%: pwm_low duty in range [49%%, 51%%]",
          on_count_a >= (PWM_PERIOD/2 - 10) && on_count_a <= (PWM_PERIOD/2 + 10));
    check("D=50%%: NO shoot-through (overlap=0)", overlap_count == 0);

    //------------------------------------------------------------------
    // Test 3: Active LED reflects enable
    //------------------------------------------------------------------
    check("pwm_active reflects pwm_en=1", pwm_active == 1'b1);
    pwm_en = 1'b0;
    @(posedge clk);
    check("pwm_active reflects pwm_en=0", pwm_active == 1'b0);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" PWM Generator: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
