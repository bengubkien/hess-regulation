//======================================================================
// @file       tb_scalers.v
// @brief      Testbench for all 5 scaler modules.
//             Verifies ADC → fixed-point conversion at 3 operating points.
//======================================================================
`timescale 1 ns / 1 ns

module tb_scalers ();

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg  [11:0] adc_in;

  wire signed [31:0] i_sc_out;
  wire signed [31:0] v_bus_out;
  wire signed [31:0] i_bat_out;
  wire signed [31:0] v_sc_out;
  wire signed [31:0] v_bat_out;

  //--------------------------------------------------------------------
  // Test infrastructure
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check_output;
    input [255:0] name;
    input signed [31:0] actual;
    input signed [31:0] expected;
    input signed [31:0] tolerance;
    begin
      total_tests = total_tests + 1;
      if (actual >= expected - tolerance && actual <= expected + tolerance) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: actual=%0d, expected=%0d (tol=%0d)", name, actual, expected, tolerance);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: actual=%0d, expected=%0d (tol=%0d)", name, actual, expected, tolerance);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT instantiations
  //--------------------------------------------------------------------
  scaler_sc_current DUT_I_SC (
    .i_sc_raw    (adc_in),
    .i_sc_scaled (i_sc_out)
  );

  scaler_load_voltage DUT_V_BUS (
    .v_bus_raw    (adc_in),
    .v_bus_scaled (v_bus_out)
  );

  scaler_bat_current DUT_I_BAT (
    .i_bat_raw    (adc_in),
    .i_bat_scaled (i_bat_out)
  );

  scaler_sc_voltage DUT_V_SC (
    .v_sc_raw    (adc_in),
    .v_sc_scaled (v_sc_out)
  );

  scaler_bat_voltage DUT_V_BAT (
    .v_bat_raw    (adc_in),
    .v_bat_scaled (v_bat_out)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  // We test 3 ADC values: 0, 2048 (half-scale), 4095 (full-scale).
  // Expected values are computed from the scaler equations manually.
  // Tolerance = 16 LSBs (very small in Q12.20 ~ 0.000015 physical units)
  localparam TOL = 32'd16;

  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.1: Scalers");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: ADC = 0
    //------------------------------------------------------------------
    adc_in = 12'd0;
    #10;
    $display("--- ADC = 0 ---");
    // expected values from MATLAB script
    check_output("I_SC  ADC=0 ", i_sc_out,   32'sd20114917, TOL);
    check_output("V_BUS ADC=0 ", v_bus_out,  32'sd82331,    TOL);
    check_output("I_BAT ADC=0 ", i_bat_out,  32'sd19931931, TOL);
    check_output("V_SC  ADC=0 ", v_sc_out,   -32'sd267281,  TOL);
    check_output("V_BAT ADC=0 ", v_bat_out,  -32'sd59165,   TOL);

    //------------------------------------------------------------------
    // Test 2: ADC = 2048 (half-scale)
    //------------------------------------------------------------------
    adc_in = 12'd2048;
    #10;
    $display("--- ADC = 2048 ---");
    check_output("I_SC  ADC=2048", i_sc_out,   32'sd552421,   TOL);
    check_output("V_BUS ADC=2048", v_bus_out,  32'sd44056987, TOL);
    check_output("I_BAT ADC=2048", i_bat_out,  32'sd664347,   TOL);
    check_output("V_SC  ADC=2048", v_sc_out,   32'sd15764463, TOL);
    check_output("V_BAT ADC=2048", v_bat_out,  32'sd16197859, TOL);

    //------------------------------------------------------------------
    // Test 3: ADC = 4095 (full-scale)
    //------------------------------------------------------------------
    adc_in = 12'd4095;
    #10;
    $display("--- ADC = 4095 ---");
    check_output("I_SC  ADC=4095", i_sc_out,   -32'sd19000523, TOL);
    check_output("V_BUS ADC=4095", v_bus_out,  32'sd88010171,  TOL);
    check_output("I_BAT ADC=4095", i_bat_out,  -32'sd18593829, TOL);
    check_output("V_SC  ADC=4095", v_sc_out,   32'sd31788379,  TOL);
    check_output("V_BAT ADC=4095", v_bat_out,  32'sd32446945,  TOL);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Scalers: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
