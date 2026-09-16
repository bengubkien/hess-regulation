// Checks the IIR filter, static and dynamic:
//
//   1. Step response, converging to the final value.
//   2. Negative step.
//   3. High-frequency attenuation, i.e. that it really is a low pass.
//   4. Reset mid-operation clearing the state.

`timescale 1 ns / 1 ns

module tb_iir_filter ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us, the 250 kHz loop clock
  parameter Q20 = 1 << 20;    // 2^20, to scale sfix32_En20

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset;
  reg  signed [31:0] signal_in;
  wire signed [31:0] filtered_out;

  //--------------------------------------------------------------------
  // Test harness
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
  // DUT
  //--------------------------------------------------------------------
  iir_filter DUT (
    .clk             (clk),
    .reset           (reset),
    .signal          (signal_in),
    .filtered_signal (filtered_out)
  );

  //--------------------------------------------------------------------
  // Clock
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
    $display(" Phase 1.2: IIR filter");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: reset clears the output
    //------------------------------------------------------------------
    reset = 1'b1;
    signal_in = 10 * Q20; // 10.0 in fixed point
    repeat (5) @(posedge clk);
    check("Reset clears the output", filtered_out == 32'd0);

    //------------------------------------------------------------------
    // Test 2: step response, the output converges to the input
    //------------------------------------------------------------------
    reset = 1'b0;
    step_value = 10 * Q20; // 10.0
    signal_in = step_value;
    repeat (200) @(posedge clk); // let it settle, about 20 time constants
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Step response: in = %0d, out = %0d, error = %0d", step_value, settled_value, error);
    // The error must be below 1% of the input: 0.1 * 2^20, about 104858
    check("Step response settles within 1%%", error < 32'sd104858);

    //------------------------------------------------------------------
    // Test 3: negative step, the output follows a negative input
    //------------------------------------------------------------------
    step_value = -5 * Q20; // -5.0
    signal_in = step_value;
    repeat (200) @(posedge clk);
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Negative step: in = %0d, out = %0d, error = %0d", step_value, settled_value, error);
    check("Negative step settles within 1%%", error < 32'sd52429);

    //------------------------------------------------------------------
    // Test 4: a reset mid-operation clears the state
    //------------------------------------------------------------------
    reset = 1'b1;
    @(posedge clk);
    @(posedge clk);
    check("Reset mid-operation clears the output", filtered_out == 32'd0);
    reset = 1'b0;

    //------------------------------------------------------------------
    // Test 5: the filter attenuates high frequency
    //------------------------------------------------------------------
    // Alternating input at Nyquist/2: the output amplitude must settle below
    // the input amplitude
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    // The output amplitude must be well below 10*Q20
    check("High-frequency attenuation: output below 50%% of input",
      (filtered_out < 5 * Q20) && (filtered_out > -5 * Q20));

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" IIR filter: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
