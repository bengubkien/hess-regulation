//======================================================================
// @file       tb_control_subsystem.v
// @brief      Testbench for the control subsystem.
//             Uses simple plant models to close the loop for both
//             converters and verifies duty cycle convergence.
//
// Switch mapping (control_switches[7:0] = SW[9:2]):
//   [0] = SW[2]: Converter select (display)
//   [1] = SW[3]: V_bus PI enable (also reset_n for PI_V_BUS)
//   [2] = SW[4]: V_sc PI enable (also reset for PI_V_SC)
//   [3] = SW[5]: Feedforward enable
//   [4] = SW[6]: PWM1 enable (unused here)
//   [5] = SW[7]: PWM2 enable (unused here)
//   [6] = SW[8]: Communication enable (unused here)
//   [7] = SW[9]: Gain Scheduling enable
//======================================================================
`timescale 1 ns / 1 ns

module tb_control_subsystem ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 5000; // 5 us
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg [7:0]          control_switches;

  // Measured signals (from plant models)
  reg  signed [31:0] i_sc_meas;
  reg  signed [31:0] i_bat_meas;
  reg  signed [31:0] v_sc_meas;
  reg  signed [31:0] v_bat_meas;
  reg  signed [31:0] v_bus_meas;

  // References (from external/UART)
  reg  signed [31:0] i_sc_ref;
  reg  signed [31:0] i_bat_ref;
  reg  signed [31:0] v_sc_ref;
  reg  signed [31:0] v_bus_ref;

  // Outputs
  wire [11:0] d_1;
  wire [11:0] d_2;

  //--------------------------------------------------------------------
  // Simplified plant models
  //--------------------------------------------------------------------
  // Conv 1: d_1 → I_sc (integrator), I_sc → V_bus (integrator)
  // Conv 2: d_2 → I_bat (integrator), I_bat → V_sc (integrator)
  localparam signed [31:0] K_I = 32'sd5243;   // ~0.005 in Q20
  localparam signed [31:0] K_V = 32'sd1049;   // ~0.001 in Q20

  reg signed [63:0] prod;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_meas  <= 32'sd0;
      i_bat_meas <= 32'sd0;
      v_bus_meas <= 40 * Q20;  // Start at 40V
      v_sc_meas  <= 20 * Q20;  // Start at 20V
      v_bat_meas <= 24 * Q20;  // Battery at 24V (constant)
    end else begin
      // Conv1: duty → current
      prod = K_I * {20'd0, d_1};
      i_sc_meas <= i_sc_meas + prod[31:0];

      // Conv1: current → bus voltage
      prod = K_V * i_sc_meas;
      v_bus_meas <= v_bus_meas + prod[51:20];

      // Conv2: duty → current
      prod = K_I * {20'd0, d_2};
      i_bat_meas <= i_bat_meas + prod[31:0];

      // Conv2: current → SC voltage
      prod = K_V * i_bat_meas;
      v_sc_meas <= v_sc_meas + prod[51:20];
    end
  end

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
  control_subsystem DUT (
    .clk              (clk),
    .reset_n          (reset_n),
    .control_switches (control_switches),
    .i_sc             (i_sc_meas),
    .i_bat            (i_bat_meas),
    .v_sc             (v_sc_meas),
    .v_bat            (v_bat_meas),
    .v_bus            (v_bus_meas),
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref),
    .d_1              (d_1),
    .d_2              (d_2)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 3 — TB 3.2: Control Subsystem");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Reset — all duty cycles should be 0
    //------------------------------------------------------------------
    reset_n = 1'b0;
    control_switches = 8'b0000_0000; // All disabled
    i_sc_ref  = 32'sd0;
    i_bat_ref = 32'sd0;
    v_sc_ref  = 30 * Q20;
    v_bus_ref = 48 * Q20;
    repeat (5) @(posedge clk);
    check("Reset: d_1 = 0", d_1 == 12'd0);
    check("Reset: d_2 = 0", d_2 == 12'd0);

    //------------------------------------------------------------------
    // Test 2: Conv1 only — manual current ref, no voltage PI
    //         SW[3]=0 → manual I_sc_ref used directly
    //         SW[5]=0 → no feedforward
    //------------------------------------------------------------------
    reset_n = 1'b1;
    control_switches = 8'b0000_0000; // All PI/FF/GS disabled
    i_sc_ref = 2 * Q20; // 2A reference
    i_bat_ref = 32'sd0;
    $display("  Test 2: Conv1, manual I_ref=2A, no voltage PI...");
    repeat (2000) @(posedge clk);
    $display("  d_1=%0d, I_sc=%0d (%0dA)",
             d_1, i_sc_meas, i_sc_meas / Q20);
    check("Conv1 manual: d_1 > 0 (driving current)", d_1 > 12'd0);

    //------------------------------------------------------------------
    // Test 3: Conv1 with feedforward enabled
    //         SW[5]=1 → feedforward on
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    reset_n = 1'b1;
    control_switches = 8'b0000_1000; // SW[5] = feedforward enable
    i_sc_ref = 2 * Q20;
    $display("  Test 3: Conv1 + feedforward...");
    repeat (2000) @(posedge clk);
    $display("  d_1=%0d (with FF), I_sc=%0d", d_1, i_sc_meas);
    check("Conv1+FF: d_1 > 0", d_1 > 12'd0);

    //------------------------------------------------------------------
    // Test 4: Both converters, manual current refs
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    reset_n = 1'b1;
    control_switches = 8'b0000_1000; // FF only
    i_sc_ref  = 2 * Q20;  // 2A
    i_bat_ref = 1 * Q20;  // 1A
    $display("  Test 4: Both converters, I_sc=2A, I_bat=1A...");
    repeat (3000) @(posedge clk);
    $display("  d_1=%0d, d_2=%0d", d_1, d_2);
    check("Both conv: d_1 > 0", d_1 > 12'd0);
    check("Both conv: d_2 > 0", d_2 > 12'd0);

    //------------------------------------------------------------------
    // Test 5: Duty cycle saturation — large error should cap at ~90%
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    reset_n = 1'b1;
    control_switches = 8'b0000_0000;
    i_sc_ref = 50 * Q20; // Very large reference
    repeat (2000) @(posedge clk);
    $display("  Saturation test: d_1=%0d (max=3686)", d_1);
    check("Saturation: d_1 <= 3686 (~90%%)", d_1 <= 12'd3686);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Control Subsystem: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
