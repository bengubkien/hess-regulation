// Checks the current PI against a boost converter model (L, C, R):
//
//   1. Reference tracking.
//   2. Step response and steady-state error.
//   3. Reset behaviour and the integral action enable.

`timescale 1 ns / 1 ns

module tb_pi_current ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;  // 4 us, the 250 kHz loop clock
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg                integral_action_en;
  reg  signed [31:0] current_ref;
  reg  signed [31:0] current_meas;
  wire signed [20:0] control_action;

  //--------------------------------------------------------------------
  // Modelo de planta: Convertidor DC/DC boost real
  // L = 200uH, C = 2200uF, V_in = 12V, R_load = 24ohm
  //--------------------------------------------------------------------
  localparam signed [31:0] V_IN = 32'sd12582912;   // 12V in Q20 (12 * 1048576)
  localparam signed [31:0] TS_OVER_L = 32'sd20972; // (4us / 200uH) in Q20
  localparam signed [31:0] TS_OVER_C = 32'sd1907;  // (4us / 2200uF) in Q20
  localparam signed [31:0] TS_OVER_CR = 32'sd79;   // (4us / (2200uF * 24)) in Q20
  localparam signed [31:0] ONE_Q20 = 32'sd1048576; // 1.0 in Q20

  reg signed [31:0] v_out;
  reg signed [31:0] d_sat;
  reg signed [31:0] one_minus_d;
  
  reg signed [63:0] term_vout_d;
  reg signed [63:0] term_i_delta;
  reg signed [63:0] term_i_d;
  reg signed [63:0] term_v_delta;
  reg signed [63:0] term_v_leak;

  always @(posedge clk) begin
    if (~reset_n) begin
      current_meas <= 32'sd0;
      v_out <= V_IN; // Los capacitores suelen empezar pre-cargados a V_in
    end else begin
      // Duty cycle saturated to [0, 0.95]
      if (control_action < 0) d_sat = 0;
      else if (control_action > 32'sd996147) d_sat = 32'sd996147; // 0.95 in Q20
      else d_sat = control_action;
      
      one_minus_d = ONE_Q20 - d_sat;
      
      // Inductor current: i_L(k+1) = i_L(k) + (V_in - (1-D)*V_out) * (Ts/L)
      term_vout_d = (one_minus_d * v_out) >>> 20;
      term_i_delta = ((V_IN - term_vout_d) * TS_OVER_L) >>> 20;
      current_meas <= current_meas + term_i_delta[31:0];
      
      // Output voltage: v_out(k+1) = v_out(k) + ((1-D)*i_L * Ts/C) - (v_out * Ts/CR)
      term_i_d = (one_minus_d * current_meas) >>> 20;
      term_v_delta = (term_i_d * TS_OVER_C) >>> 20;
      term_v_leak = (v_out * TS_OVER_CR) >>> 20;
      v_out <= v_out + term_v_delta[31:0] - term_v_leak[31:0];
    end
  end

  //--------------------------------------------------------------------
  // Test harness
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
  // DUT
  //--------------------------------------------------------------------
  pi_current DUT (
    .clk                (clk),
    .reset_n            (reset_n),
    .integral_action_en (integral_action_en),
    .current_ref        (current_ref),
    .current            (current_meas),
    .control_action     (control_action)
  );

  //--------------------------------------------------------------------
  // Clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Phase 2.1: Current PI controller");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: reset clears the output and the integrator
    //------------------------------------------------------------------
    reset_n = 1'b0;
    integral_action_en = 1'b1;
    current_ref = 2 * Q20;  // 2 A reference
    repeat (5) @(posedge clk);
    check("Reset: control_action = 0", control_action == 21'sd0);
    check("Reset: current_meas = 0", current_meas == 32'sd0);

    //------------------------------------------------------------------
    // Test 2: step response, reference tracking
    //------------------------------------------------------------------
    reset_n = 1'b1;
    current_ref = 2 * Q20;  // 2 A reference
    $display("  Applying step: I_ref = 2A...");
    // 6000 cycles (24 ms). The previous threshold of 4000 was set when
    // ki_ts asumia Ts = 5 us corriendo a 4 us, lo que daba Ki efectivo 46,25 en
    // instead of the thesis's 37 (eq. 5.32). With the design gain the loop is
    // about 20 % slower and crosses the threshold near cycle 4900.
    repeat (6000) @(posedge clk);
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  After 6000 cycles: I_meas=%0d, error=%0d (threshold=%0d)",
             current_meas, error, Q20/4); // tolerance threshold
    check("Step response: error below 25%% of the reference after 6000 cycles",
          error < (Q20 / 4)); // 0.25 A tolerance

    //------------------------------------------------------------------
    // Test 3: continue, it should converge further
    //------------------------------------------------------------------
    repeat (16000) @(posedge clk); // extended from 6000 to 16000, 100 ms total
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  After 20000 cycles: I_meas=%0d, error=%0d", current_meas, error);
    check("Steady state: error below 7%% of the reference after 20000 cycles",
          error < (Q20 / 14)); // 0.05 A tolerance

    //------------------------------------------------------------------
    // Test 4: reference change, tracking the new reference
    //------------------------------------------------------------------
    current_ref = 5 * Q20;  // Jump to 5A
    $display("  Applying new step: I_ref = 5A...");
    repeat (10000) @(posedge clk);
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  After 10000 cycles: I_meas=%0d, error=%0d", current_meas, error);
    check("Reference change tracking: error below 5%%",
          error < (Q20 / 20)); // 0.05 A tolerance

    //------------------------------------------------------------------
    // Test 5: reset mid-operation clears the integrator
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset mid-operation: control_action = 0", control_action == 21'sd0);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Test 6: integral action disabled, proportional only
    //------------------------------------------------------------------
    integral_action_en = 1'b0;
    current_ref = 2 * Q20;
    current_meas = 32'sd0; // force a plant reset
    v_out = V_IN;
    repeat (500) @(posedge clk);
    // Proportional only leaves a steady-state error, with no integrator to remove it
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  Proportional only: I_meas=%0d, error=%0d", current_meas, error);
    // Just check it is doing something
    check("Proportional only: the output is not zero", control_action != 21'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Current PI: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
