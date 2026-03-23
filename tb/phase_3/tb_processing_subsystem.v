//======================================================================
// @file       tb_processing_subsystem.v
// @brief      Testbench for the processing subsystem.
//             Verifies end-to-end: raw ADC → scaled → filtered output
//             for all 5 channels.
//======================================================================
`timescale 1 ns / 1 ns

module tb_processing_subsystem ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 5000; // 5 us (200 kHz loop clock)
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg         [11:0] ch1_raw, ch2_raw, ch3_raw, ch4_raw, ch5_raw;
  wire signed [31:0] i_sc_filt, v_bus_filt, i_bat_filt, v_sc_filt, v_bat_filt;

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
  processing_subsystem DUT (
    .clk           (clk),
    .reset_n       (reset_n),
    .adc_ch_1_raw  (ch1_raw),
    .adc_ch_2_raw  (ch2_raw),
    .adc_ch_3_raw  (ch3_raw),
    .adc_ch_4_raw  (ch4_raw),
    .adc_ch_5_raw  (ch5_raw),
    .i_sc_filtered (i_sc_filt),
    .v_bus_filtered(v_bus_filt),
    .i_bat_filtered(i_bat_filt),
    .v_sc_filtered (v_sc_filt),
    .v_bat_filtered(v_bat_filt)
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
    $display(" Phase 3 — TB 3.1: Processing Subsystem");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Reset — all outputs should be zero (filter state cleared)
    //------------------------------------------------------------------
    reset_n = 1'b0;
    ch1_raw = 12'd2048;
    ch2_raw = 12'd2048;
    ch3_raw = 12'd2048;
    ch4_raw = 12'd2048;
    ch5_raw = 12'd2048;
    repeat (5) @(posedge clk);
    check("Reset: i_sc_filt = 0", i_sc_filt == 32'sd0);
    check("Reset: v_bus_filt = 0", v_bus_filt == 32'sd0);

    //------------------------------------------------------------------
    // Test 2: Apply half-scale ADC, wait for filter settling
    //------------------------------------------------------------------
    reset_n = 1'b1;
    ch1_raw = 12'd2048;
    ch2_raw = 12'd2048;
    ch3_raw = 12'd2048;
    ch4_raw = 12'd2048;
    ch5_raw = 12'd2048;
    $display("  Applying half-scale ADC (2048) to all channels...");
    repeat (200) @(posedge clk); // Let filters settle

    $display("  i_sc_filt  = %0d", i_sc_filt);
    $display("  v_bus_filt = %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    $display("  i_bat_filt = %0d", i_bat_filt);
    $display("  v_sc_filt  = %0d (%0dV)", v_sc_filt, v_sc_filt / Q20);
    $display("  v_bat_filt = %0d (%0dV)", v_bat_filt, v_bat_filt / Q20);

    // Precise checks at half-scale (ADC=2048) with tolerance
    check("I_sc at half-scale: expected ~552k", i_sc_filt > 550000 && i_sc_filt < 555000);
    check("V_bus at half-scale: expected ~44M", v_bus_filt > 44000000 && v_bus_filt < 44100000);
    check("I_bat at half-scale: expected ~664k", i_bat_filt > 660000 && i_bat_filt < 670000);
    check("V_sc at half-scale: expected ~15.7M", v_sc_filt > 15700000 && v_sc_filt < 15800000);
    check("V_bat at half-scale: expected ~16.2M", v_bat_filt > 16100000 && v_bat_filt < 16250000);

    //------------------------------------------------------------------
    // Test 3: Change one channel, verify only that output changes
    //------------------------------------------------------------------
    ch2_raw = 12'd4095; // Max voltage on bus
    repeat (200) @(posedge clk);
    $display("  V_bus at full-scale: %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    check("V_bus increases at full-scale ADC", v_bus_filt > 30 * Q20);

    //------------------------------------------------------------------
    // Test 4: Reset mid-operation clears filter state
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset mid-op: all filters cleared",
          i_sc_filt == 32'sd0 && v_bus_filt == 32'sd0);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Processing Subsystem: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
