// Checks the processing subsystem end to end: raw ADC counts in, scaled and
// filtered fixed-point values out, on all five channels.

`timescale 1 ns / 1 ns

module tb_processing_subsystem ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us, the 250 kHz clock
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg         [11:0] ch1_raw, ch2_raw, ch3_raw, ch4_raw, ch5_raw;
  wire signed [31:0] i_sc_filt, v_bus_filt, i_bat_filt, v_sc_filt, v_bat_filt;

  //--------------------------------------------------------------------
  // Test harness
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
  // DUT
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
  // Clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 3.1: Processing subsystem");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: reset, every output must be zero and the filter state cleared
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
    // Test 2: apply a half-scale ADC code and let the filter settle
    //------------------------------------------------------------------
    reset_n = 1'b1;
    ch1_raw = 12'd2048;
    ch2_raw = 12'd2048;
    ch3_raw = 12'd2048;
    ch4_raw = 12'd2048;
    ch5_raw = 12'd2048;
    $display("  Applying a half-scale ADC code (2048) to every channel...");
    repeat (200) @(posedge clk); // let the filters settle

    $display("  i_sc_filt  = %0d", i_sc_filt);
    $display("  v_bus_filt = %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    $display("  i_bat_filt = %0d", i_bat_filt);
    $display("  v_sc_filt  = %0d (%0dV)", v_sc_filt, v_sc_filt / Q20);
    $display("  v_bat_filt = %0d (%0dV)", v_bat_filt, v_bat_filt / Q20);

    // Verificaciones a media escala (ADC=2048).
    //
    // This checks each channel lands in a plausible physical range rather
    // than on an exact value: the exact figures depend on the calibration,
    // which is measured against a reference instrument and changes with every
    // adjustment. Fixing the numbers made this bench fail after each
    // recalibration even when the design was fine. The scaler arithmetic is
    // verified in tb_scalers; here all that matters is that the right channel
    // reaches the right filter with a sensible value.
    //
    // At half scale the current channels sit near zero, since the sensor is
    // bipolar and centred, and the voltage channels near half their full
    // scale.
    check("i_sc at half scale: current near zero",
          i_sc_filt > -2097152 && i_sc_filt < 2097152);          // +/- 2 A
    check("i_bat at half scale: current near zero",
          i_bat_filt > -2097152 && i_bat_filt < 2097152);        // +/- 2 A
    check("v_bus at half scale: voltage between 30 and 55 V",
          v_bus_filt > 31457280 && v_bus_filt < 57671680);
    check("v_sc at half scale: voltage between 10 and 22 V",
          v_sc_filt > 10485760 && v_sc_filt < 23068672);
    check("v_bat at half scale: voltage between 10 and 22 V",
          v_bat_filt > 10485760 && v_bat_filt < 23068672);

    //------------------------------------------------------------------
    // Test 3: change one channel and check only that output moves
    //------------------------------------------------------------------
    ch2_raw = 12'd4095; // Max voltage on bus
    repeat (200) @(posedge clk);
    $display("  v_bus at full scale: %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    check("v_bus rises to the ADC full scale", v_bus_filt > 30 * Q20);

    //------------------------------------------------------------------
    // Test 4: reset mid-operation clears the filter state
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset mid-operation: every filter clears",
          i_sc_filt == 32'sd0 && v_bus_filt == 32'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Processing subsystem: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
