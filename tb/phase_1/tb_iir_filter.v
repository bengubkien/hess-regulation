//======================================================================
// @file       tb_iir_filter.v
// @brief      Testbench for the IIR filter module.
//             Verifies step response settling, reset behavior, and
//             frequency-domain attenuation.
//======================================================================
`timescale 1 ns / 1 ns

module tb_iir_filter ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 5000; // 5 us → 200 kHz loop clock
  parameter Q20 = 1 << 20;    // 2^20 for sfix32_En20 scaling

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset;
  reg  signed [31:0] signal_in;
  wire signed [31:0] filtered_out;

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer i;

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
  iir_filter DUT (
    .clk             (clk),
    .reset           (reset),
    .signal          (signal_in),
    .filtered_signal (filtered_out)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  reg signed [31:0] step_value;
  reg signed [31:0] settled_value;
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.2: IIR Filter");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Reset clears output
    //------------------------------------------------------------------
    reset = 1'b1;
    signal_in = 10 * Q20; // 10.0 in fixed-point
    repeat (5) @(posedge clk);
    check("Reset clears output", filtered_out == 32'd0);

    //------------------------------------------------------------------
    // Test 2: Step response — output converges to input
    //------------------------------------------------------------------
    reset = 1'b0;
    step_value = 10 * Q20; // 10.0
    signal_in = step_value;
    repeat (200) @(posedge clk); // Wait for settling (~20 time constants)
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Step response: input=%0d, output=%0d, error=%0d", step_value, settled_value, error);
    // Error should be < 1% of input = 0.1 * 2^20 ≈ 104858
    check("Step response settles within 1%%", error < 32'sd104858);

    //------------------------------------------------------------------
    // Test 3: Negative step — output tracks negative input
    //------------------------------------------------------------------
    step_value = -5 * Q20; // -5.0
    signal_in = step_value;
    repeat (200) @(posedge clk);
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Neg step: input=%0d, output=%0d, error=%0d", step_value, settled_value, error);
    check("Negative step settles within 1%%", error < 32'sd52429);

    //------------------------------------------------------------------
    // Test 4: Reset mid-operation clears state
    //------------------------------------------------------------------
    reset = 1'b1;
    @(posedge clk);
    @(posedge clk);
    check("Reset mid-operation clears output", filtered_out == 32'd0);
    reset = 1'b0;

    //------------------------------------------------------------------
    // Test 5: Filter attenuates high-frequency input
    //------------------------------------------------------------------
    // Apply alternating signal (Nyquist/2 frequency), check output amplitude
    // is less than input amplitude after settling
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    // Output amplitude should be much smaller than 10*Q20
    check("HF attenuation: output < 50%% of input",
      (filtered_out < 5 * Q20) && (filtered_out > -5 * Q20));

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" IIR Filter: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
