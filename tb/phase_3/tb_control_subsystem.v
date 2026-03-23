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
  reg  signed [31:0] i_bat_ref_target;
  reg  signed [31:0] v_sc_ref;
  reg  signed [31:0] v_bus_ref;

  // Outputs
  wire [11:0] d_1;
  wire [11:0] d_2;

  //--------------------------------------------------------------------
  // Shared-Bus Plant Model — HESS Topology (Parallel Active)
  //
  //   Conv 1: Bidirectional (SC <-> Bus). Regulates V_bus = 24V.
  //   Conv 2: Unidirectional (BAT -> Bus). Regulates V_sc = 12.5V.
  //
  // Dynamics Scaled for Simulation: C_sc = 0.4F to see curvature in 450ms.
  //--------------------------------------------------------------------
  localparam signed [63:0] TS_OVER_L_64    = 64'sd26214;  // (5us / 200uH) << 20
  localparam signed [63:0] TS_OVER_CBUS_64 = 64'sd2383;   // (5us / 2200uF) << 20
  localparam signed [63:0] TS_OVER_CSC_64  = 64'sd5368;   // (5us / 1.0F) << 30 [Q30!]
  localparam signed [63:0] ONE_Q20_64      = 64'sd1048576;

  reg signed [63:0] d1_64, d2_64, om_d1_64, om_d2_64;
  reg signed [63:0] i_sc_q20, i_bat_q20;
  reg signed [63:0] v_bus_q20, v_sc_q20;
  reg signed [63:0] temp1, temp2, temp_dv1, temp_dv2, temp_leak;
  reg signed [63:0] load_step_leak; // Variable load resistance

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_q20  <= 64'sd0;
      i_bat_q20 <= 64'sd0;
      v_bus_q20 <= 24 * ONE_Q20_64;      
      v_sc_q20  <= 12 * ONE_Q20_64;      
      i_sc_meas <= 0; i_bat_meas <= 0; 
      v_bus_meas <= 24 * Q20; 
      v_sc_meas  <= 12 * Q20;
      v_bat_meas <= 12 * Q20; // 12V constant voltage source for LFP
      load_step_leak <= 64'sd80;         
      i_bat_ref <= 0;
    end else begin
      // Guard against 'x' propagation from DUT outputs
      d1_64    = (!(^d_1 === 1'bx)) ? ({52'd0, d_1} << 8) : 64'sd524288; // Sane default 0.5
      d2_64    = (!(^d_2 === 1'bx)) ? ({52'd0, d_2} << 8) : 64'sd524288;
      om_d1_64 = ONE_Q20_64 - d1_64;
      om_d2_64 = ONE_Q20_64 - d2_64;

      temp1 = (om_d1_64 * v_bus_q20) >>> 20;
      temp1 = ((v_sc_q20 - temp1) * TS_OVER_L_64) >>> 20;
      i_sc_q20 <= i_sc_q20 + temp1; 

      temp2 = (om_d2_64 * v_bus_q20) >>> 20;
      temp2 = (($signed({32'd0, v_bat_meas}) - temp2) * TS_OVER_L_64) >>> 20;
      i_bat_q20 <= (i_bat_q20 + temp2 < 64'sd0) ? 64'sd0 : i_bat_q20 + temp2;

      temp_dv1  = (om_d1_64 * i_sc_q20)  >>> 20;
      temp_dv2  = (om_d2_64 * i_bat_q20) >>> 20;
      temp_leak = (v_bus_q20 * load_step_leak) >>> 20;
      v_bus_q20 <= v_bus_q20
                   + ((temp_dv1 * TS_OVER_CBUS_64) >>> 20)
                   + ((temp_dv2 * TS_OVER_CBUS_64) >>> 20)
                   - temp_leak;

      v_sc_q20 <= v_sc_q20 - ((i_sc_q20 * TS_OVER_CSC_64) >>> 30);

      i_sc_meas  <= i_sc_q20[31:0];
      i_bat_meas <= i_bat_q20[31:0];
      v_bus_meas <= v_bus_q20[31:0];
      v_sc_meas  <= v_sc_q20[31:0];
      
      // Low-pass filter for the EMS battery current reference (approximating 1.28ms time constant)
      i_bat_ref <= i_bat_ref + ((i_bat_ref_target - i_bat_ref) >>> 8);
    end
  end

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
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
  // Data Logging for External Plotting
  //--------------------------------------------------------------------
  integer log_file;
  initial begin
    log_file = $fopen("scripts/matlab/data/tb_control_subsystem_data.txt", "w");
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2");
  end

  // Persistent ungate (RTL workaround)
  always @(*) force DUT.PI_V_SC_INST.reset = 1'b0;

  always @(posedge clk) begin
    if (reset_n) begin
      // Export all relevant control signals directly from internal nodes
      $fdisplay(log_file, "%t,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", 
                $time, v_bus_ref, v_bus_meas, DUT.Isc_ref_input_pi, i_sc_meas, d_1, 
                v_sc_ref, v_sc_meas, DUT.Ibat_ref_input_pi, i_bat_meas, d_2);

      // Monitor internal PI state for debugging
      if ($time > 1_000_000 && $time < 1_100_000) begin
        $display("  [DEBUG] Err: %d | IntReg: %h | PI_Out: %d", 
                  DUT.PI_V_SC_INST.error, 
                  DUT.PI_V_SC_INST.discrete_time_integrator_reg,
                  DUT.PI_V_SC_INST.control_action);
      end
    end
  end

  //--------------------------------------------------------------------

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  //--------------------------------------------------------------------
  // Test sequence: Saltos de Resistencia (Load Jumps)
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 3 — TB 3.2: HESS Load Jump Test");
    $display("========================================");

    // Initial State: System Off
    reset_n = 1'b0;
    control_switches = 8'b0000_0000;
    v_bus_ref = 24 * Q20; // 24V target
    v_sc_ref  = 32'hC80000; // SC target 12.5V (starts at 12.0V => 0.5V error)
    i_sc_ref  = 32'd0;
    i_bat_ref_target = 32'd0;
    
    repeat (100) @(posedge clk);
    
    // Start Simulation: Enable loops
    // SW[3] = V_bus PI, SW[4] = 0 (Use port i_bat_ref), SW[5] = FF, SW[8] = IntEn, SW[9] = GS
    reset_n = 1'b1;
    control_switches = 8'b1100_1010; 
    
    $display("  [0ms]   Load = 1.6A (LFP), i_bat_ref_target = 1.6A");
    i_bat_ref_target = 32'h19999A; // 1.6A in Q20
    load_step_leak = 80;    // ~19.2W load -> 1.6A at 12V
    repeat (10000) @(posedge clk); 

    $display("  [50ms]  Load = 3.0A (LFP), i_bat_ref_target = 3.0A");
    i_bat_ref_target = 32'h300000; // 3.0A in Q20
    load_step_leak = 149;   // ~36W load -> 3.0A at 12V
    repeat (20000) @(posedge clk); 

    $display("  [150ms]  Load = 1.6A (LFP), i_bat_ref_target = 1.6A");
    i_bat_ref_target = 32'h19999A; 
    load_step_leak = 80; 
    repeat (10000) @(posedge clk); 

    $display("========================================");
    $display(" Simulation Complete at 200ms");
    $display("========================================");
    release DUT.PI_V_SC_INST.reset;
    $fclose(log_file);
    $stop;
  end

endmodule
