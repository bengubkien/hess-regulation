// Checks the super-twisting controller in two phases:
//
//   1. Open loop: the STC core alone against step inputs.
//   2. Closed loop: with the surface calculator and a boost plant model,
//      regulating the bus voltage.

`timescale 1 ns / 1 ns

module tb_stc ();

  //--------------------------------------------------------------------
  // Parameters y constantes
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;  // 4 us (250 kHz)
  parameter Q20 = 1 << 20;
  parameter Q12 = 1 << 12;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset;
  reg  signed [31:0] s_input;
  reg  signed [31:0] alpha_in;
  reg  signed [31:0] lambda_in;
  
  // Closed-loop signals
  reg  signed [31:0] v_bus_ref;
  reg  signed [31:0] i_sc_ref;
  reg  signed [31:0] v_bus_meas;
  reg  signed [31:0] i_sc_meas;
  
  // Wires
  wire signed [31:0] w_s_surface;
  wire signed [20:0] w_u_stc;

  // Signal select, open or closed loop
  reg                use_closed_loop;
  wire signed [31:0] s_to_dut = (use_closed_loop) ? w_s_surface : s_input;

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
  s_sc SURFACE_INST (
      .v_bus(v_bus_meas),
      .v_bus_ref(v_bus_ref),
      .i_sc_ref(i_sc_ref),
      .i_sc(i_sc_meas),
      .s_sc(w_s_surface)
  );

  stc DUT (
      .clk(clk),
      .reset(reset),
      .s(s_to_dut),
      .alpha(alpha_in),
      .lambda(lambda_in),
      .u(w_u_stc)
  );

  //--------------------------------------------------------------------
  // Modelo de planta: Convertidor DC/DC boost
  // V_in = 12V, L = 200uH, C = 2200uF, R = 24ohm
  //--------------------------------------------------------------------
  localparam signed [31:0] V_IN = 32'sd12582912;   // 12V in Q20
  localparam signed [31:0] TS_OVER_L = 32'sd20972; // (4us / 200uH) in Q20
  localparam signed [31:0] TS_OVER_C = 32'sd1907;  // (4us / 2200uF) in Q20
  localparam signed [31:0] TS_OVER_CR = 32'sd79;   // (4us / (2200uF * 24)) in Q20
  localparam signed [31:0] ONE_Q20 = 32'sd1048576; // 1.0 in Q20

  reg signed [31:0] d_sat;
  reg signed [31:0] one_minus_d;
  reg signed [63:0] term_vout_d, term_i_delta, term_i_d, term_v_delta, term_v_leak;

  always @(posedge clk) begin
    if (reset) begin
      i_sc_meas <= 32'sd0;
      v_bus_meas <= V_IN;
    end else if (use_closed_loop) begin
      // Simple feedback duty: D = 0.5 + u_stc
      if (w_u_stc < -32'sd419430) d_sat = 32'sd104857; // 0.1 min
      else if (w_u_stc > 32'sd419430) d_sat = 32'sd943718; // 0.9 max
      else d_sat = 32'sd524288 + {{11{w_u_stc[20]}}, w_u_stc}; // 0.5 + u
      
      one_minus_d = ONE_Q20 - d_sat;
      
      term_vout_d = (one_minus_d * v_bus_meas) >>> 20;
      term_i_delta = ((V_IN - term_vout_d) * TS_OVER_L) >>> 20;
      i_sc_meas <= i_sc_meas + term_i_delta[31:0];
      
      term_i_d = (one_minus_d * i_sc_meas) >>> 20;
      term_v_delta = (term_i_d * TS_OVER_C) >>> 20;
      term_v_leak = (v_bus_meas * TS_OVER_CR) >>> 20;
      v_bus_meas <= v_bus_meas + term_v_delta[31:0] - term_v_leak[31:0];
    end
  end

  //--------------------------------------------------------------------
  // Simulation infrastructure
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;


  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("=======================================================");
    $display(" Phase 2.5: Super-twisting controller");
    $display("=======================================================");
    
    //------------------------------------------------------------------
    // Test 1: open loop, positive step
    //------------------------------------------------------------------
    $display("\n[PHASE 1] Unit tests");
    use_closed_loop = 0;
    reset = 1;
    s_input = 0; alpha_in = 10 * Q12; lambda_in = 5 * Q12;
    repeat (10) @(posedge clk);
    reset = 0;
    
    $display("  Applying step s = 4.0...");
    s_input = 4 * Q20;
    repeat (30) @(posedge clk); 
    check("STC Core (s=4): u < 0", w_u_stc < 0);
    
    //------------------------------------------------------------------
    // Test 2: open loop, negative step
    //------------------------------------------------------------------
    $display("  Applying step s = -0.25...");
    s_input = -(Q20 / 4);
    repeat (30) @(posedge clk);
    check("STC Core (s=-0.25): u > 0", w_u_stc > 0);

    //------------------------------------------------------------------
    // Test 3: closed-loop performance
    //------------------------------------------------------------------
    $display("\n[PHASE 2] Closed-loop performance");
    
    use_closed_loop = 1;
    reset = 1;
    v_bus_ref = 24 * Q20;
    i_sc_ref  = 0;
    alpha_in = 32'h14000; // 20.0
    lambda_in = 32'h5000; // 5.0
    repeat (10) @(posedge clk);
    reset = 0;
    
    $display("  >>> Regulating to 24V...");
    repeat (20000) @(posedge clk);
    check("Regulation at 24V: error below 1V", (v_bus_meas > 23 * Q20) && (v_bus_meas < 25 * Q20));
    
    $display("  >>> Setpoint change: 30V...");
    v_bus_ref = 30 * Q20;
    repeat (30000) @(posedge clk);
    check("Regulation at 30V: error below 1V", (v_bus_meas > 29 * Q20) && (v_bus_meas < 31 * Q20));
    
    $display("  >>> Setpoint change: 18V...");
    v_bus_ref = 18 * Q20;
    repeat (30000) @(posedge clk);
    check("Regulation at 18V: error below 1V", (v_bus_meas > 17 * Q20) && (v_bus_meas < 19 * Q20));

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("\n========================================");
    $display("STC: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
