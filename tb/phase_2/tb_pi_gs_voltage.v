//======================================================================
// @file       tb_pi_gs_voltage.v
// @brief      Testbench for the PI voltage controller with Gain Scheduling.
//             Verifies GS enable/disable and response at two operating points.
//======================================================================
`timescale 1 ns / 1 ns

module tb_pi_gs_voltage ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 5000;  // 5 us
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg                gain_scheduling_en;
  reg  signed [31:0] v_bus_ref;
  reg  signed [31:0] v_bus_meas;
  reg  signed [31:0] i_sc;      // Inductor current (scheduling variable)
  wire signed [31:0] control_action; // Output of voltage PI (I_ref)
  wire signed [20:0] duty_cycle;     // Output of current PI

  //--------------------------------------------------------------------
  // Inner Current Controller (to drive plant correctly)
  //--------------------------------------------------------------------
  pi_current PI_INNER (
    .clk                (clk),
    .reset_n            (reset_n),
    .integral_action_en (1'b1),
    .current_ref        (control_action), // I_ref from outer loop
    .current            (i_sc),
    .control_action     (duty_cycle)
  );

  //--------------------------------------------------------------------
  // Plant model: Real DC/DC Boost Converter
  // L = 200 uH, C = 2200 uF, Vin = 12V, R_load = 24 ohm
  //--------------------------------------------------------------------
  localparam signed [31:0] V_IN = 32'sd12582912;   // 12V in Q20 (12 * 1048576)
  localparam signed [31:0] TS_OVER_L = 32'sd26214; // (5us / 200uH) in Q20
  localparam signed [31:0] TS_OVER_C = 32'sd2383;  // (5us / 2200uF) in Q20
  localparam signed [31:0] TS_OVER_CR = 32'sd99;   // (5us / (2200uF * 24)) in Q20
  localparam signed [31:0] ONE_Q20 = 32'sd1048576; // 1.0 in Q20

  reg signed [31:0] d_sat;
  reg signed [31:0] one_minus_d;
  
  reg signed [63:0] term_vout_d;
  reg signed [63:0] term_i_delta;
  reg signed [63:0] term_i_d;
  reg signed [63:0] term_v_delta;
  reg signed [63:0] term_v_leak;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc <= 32'sd0;
      v_bus_meas <= V_IN; // Capacitors usually start precharged to Vin
    end else begin
      // Saturate duty cycle to [0, 0.95]
      if (duty_cycle < 0) d_sat = 0;
      else if (duty_cycle > 32'sd996147) d_sat = 32'sd996147; // 0.95 in Q20
      else d_sat = duty_cycle;
      
      one_minus_d = ONE_Q20 - d_sat;
      
      // I_L Equation: i_L(k+1) = i_L(k) + (V_in - (1-D)*V_out) * (Ts/L)
      term_vout_d = (one_minus_d * v_bus_meas) >>> 20;
      term_i_delta = ((V_IN - term_vout_d) * TS_OVER_L) >>> 20;
      i_sc <= i_sc + term_i_delta[31:0];
      
      // V_out Equation: v_out(k+1) = v_out(k) + ((1-D)*i_L * Ts/C) - (v_out * Ts/CR)
      term_i_d = (one_minus_d * i_sc) >>> 20;
      term_v_delta = (term_i_d * TS_OVER_C) >>> 20;
      term_v_leak = (v_bus_meas * TS_OVER_CR) >>> 20;
      v_bus_meas <= v_bus_meas + term_v_delta[31:0] - term_v_leak[31:0];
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
  pi_gs_voltage DUT (
    .clk                (clk),
    .reset_n            (reset_n),
    .gain_scheduling_en (gain_scheduling_en),
    .v_bus_ref          (v_bus_ref),
    .v_bus              (v_bus_meas),
    .i_sc               (i_sc),
    .control_action     (control_action)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Data Logging for External Plotting
  //--------------------------------------------------------------------
  integer log_file;
  initial begin
    log_file = $fopen("scripts/matlab/data/tb_pi_gs_voltage_data.txt", "w");
    $fdisplay(log_file, "time,v_ref,v_meas,i_ref");
  end

  always @(posedge clk) begin
    if (reset_n) begin
      $fdisplay(log_file, "%t,%d,%d,%d", $time, v_bus_ref, v_bus_meas, control_action);
    end
  end

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Phase 2 — TB 2.3: PI GS Voltage Controller");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Reset — output and integrator = 0
    //------------------------------------------------------------------
    reset_n = 1'b0;
    gain_scheduling_en = 1'b1;
    v_bus_ref = 30 * Q20; // 30V reference
    repeat (5) @(posedge clk);
    check("Reset: control_action = 0", control_action == 32'sd0);
    check("Reset: i_sc = 0", i_sc == 32'sd0);

    //------------------------------------------------------------------
    // Test 2: Step response — reference tracking
    //------------------------------------------------------------------
    reset_n = 1'b1;
    v_bus_ref = 30 * Q20; // 30V reference
    $display("  Applying step: V_ref = 30V...");
    repeat (4000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  After 4000 clks: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Step response: early check", error < (10 * Q20));

    //------------------------------------------------------------------
    // Test 3: Continue — should converge closer
    //------------------------------------------------------------------
    repeat (160000) @(posedge clk); 
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  After 164000 clks total: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Steady-state: error < 7%% of ref", error < (30 * Q20 / 14));

    //------------------------------------------------------------------
    // Test 4: Reference change — track new reference
    //------------------------------------------------------------------
    v_bus_ref = 20 * Q20;  // Jump to 20V
    $display("  Applying new step: V_ref = 20V...");
    repeat (100000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  After 100000 clks for new step: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Ref change tracking: error < 5%%", error < (20 * Q20 / 20));

    //------------------------------------------------------------------
    // Test 5: Reset mid-operation — clears integrator
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset mid-op: control_action = 0", control_action == 32'sd0);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Test 6: Gain Scheduling disable — Fixed gains mode
    //------------------------------------------------------------------
    gain_scheduling_en = 1'b0;
    v_bus_ref = 30 * Q20;
    repeat (100000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  Fixed gains mode: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Fixed gains mode: moving towards ref", v_bus_meas > 20 * Q20);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" PI GS Voltage: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $fclose(log_file);
    $stop;
  end

endmodule
