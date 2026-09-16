// Checks adc_scaler on all five channels: that each calibration line maps raw
// ADC counts to the right engineering units, including the negative slope on
// the current channels.

`timescale 1 ns / 1 ns

module tb_scalers ();

  //--------------------------------------------------------------------
  // Test case parameters
  //--------------------------------------------------------------------
  localparam signed [31:0] G_POS  =  32'sd21456;    // pendiente positiva
  localparam signed [31:0] O_POS  =  32'sd904320;
  localparam signed [31:0] G_NEG  = -32'sd9456;     // pendiente negativa
  localparam signed [31:0] O_NEG  =  32'sd19994879;
  localparam signed [31:0] G_ONE  =  32'sd1;        // unity gain
  localparam signed [31:0] O_ZER  =  32'sd0;
  localparam signed [31:0] G_NUL  =  32'sd0;        // offset only
  localparam signed [31:0] O_NEGV = -32'sd59165;

  reg [11:0] adc_in;

  wire signed [31:0] out_pos, out_neg, out_one, out_nul;
  wire signed [31:0] i_sc_out, v_bus_out, i_bat_out, v_sc_out, v_bat_out;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;
  integer code;
  integer bad;

  task check_eq;
    input [511:0]       name;
    input signed [31:0] actual;
    input signed [31:0] expected;
    begin
      total_tests = total_tests + 1;
      if (actual === expected) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: %0d", name, actual);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: got %0d, expected %0d", name, actual, expected);
      end
    end
  endtask

  // Check a calibrated channel lands in a plausible physical range.
  task check_range;
    input [511:0]       name;
    input signed [31:0] actual;
    input signed [31:0] lo;
    input signed [31:0] hi;
    begin
      total_tests = total_tests + 1;
      if (actual >= lo && actual <= hi) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: %0d", name, actual);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: %0d outside [%0d, %0d]", name, actual, lo, hi);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instancias bajo prueba
  //--------------------------------------------------------------------
  adc_scaler #(.GAIN(G_POS), .OFFSET(O_POS))  DUT_POS (.adc_raw(adc_in), .scaled(out_pos));
  adc_scaler #(.GAIN(G_NEG), .OFFSET(O_NEG))  DUT_NEG (.adc_raw(adc_in), .scaled(out_neg));
  adc_scaler #(.GAIN(G_ONE), .OFFSET(O_ZER))  DUT_ONE (.adc_raw(adc_in), .scaled(out_one));
  adc_scaler #(.GAIN(G_NUL), .OFFSET(O_NEGV)) DUT_NUL (.adc_raw(adc_in), .scaled(out_nul));

  // All five channels with the calibration in use. Must match
  // processing_subsystem.v y con interfaz-python/gui/calibration.py.
  adc_scaler #(.GAIN(-32'sd9456),  .OFFSET( 32'sd19994879)) CH_I_SC  (.adc_raw(adc_in), .scaled(i_sc_out));
  adc_scaler #(.GAIN( 32'sd21456), .OFFSET( 32'sd904320))   CH_V_BUS (.adc_raw(adc_in), .scaled(v_bus_out));
  adc_scaler #(.GAIN(-32'sd9512),  .OFFSET( 32'sd20014668)) CH_I_BAT (.adc_raw(adc_in), .scaled(i_bat_out));
  adc_scaler #(.GAIN( 32'sd7730),  .OFFSET( 32'sd473560))   CH_V_SC  (.adc_raw(adc_in), .scaled(v_sc_out));
  adc_scaler #(.GAIN( 32'sd7755),  .OFFSET(-32'sd86298))    CH_V_BAT (.adc_raw(adc_in), .scaled(v_bat_out));

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1.1: Signal scalers");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: arithmetic at the key codes
    //------------------------------------------------------------------
    $display("--- Arithmetic at the key codes ---");
    adc_in = 12'd0;    #10;
    check_eq("positive slope, code 0", out_pos, O_POS);
    check_eq("negative slope, code 0", out_neg, O_NEG);
    check_eq("unity gain, code 0",  out_one, 32'sd0);
    check_eq("zero gain, code 0",      out_nul, O_NEGV);

    adc_in = 12'd2048; #10;
    check_eq("positive slope, code 2048", out_pos, G_POS * 2048 + O_POS);
    check_eq("negative slope, code 2048", out_neg, G_NEG * 2048 + O_NEG);
    check_eq("unity gain, code 2048",  out_one, 32'sd2048);
    check_eq("zero gain, code 2048",      out_nul, O_NEGV);

    adc_in = 12'd4095; #10;
    check_eq("positive slope, full scale", out_pos, G_POS * 4095 + O_POS);
    check_eq("negative slope, full scale", out_neg, G_NEG * 4095 + O_NEG);
    check_eq("unity gain, full scale",  out_one, 32'sd4095);

    //------------------------------------------------------------------
    // Test 2: sweep all 4096 codes
    //------------------------------------------------------------------
    $display("--- Full sweep of the ADC range ---");
    bad = 0;
    for (code = 0; code < 4096; code = code + 1) begin
      adc_in = code[11:0];
      #1;
      if (out_pos !== G_POS * code + O_POS) bad = bad + 1;
      if (out_neg !== G_NEG * code + O_NEG) bad = bad + 1;
    end
    total_tests = total_tests + 1;
    if (bad == 0) begin
      pass_count = pass_count + 1;
      $display("[PASS] full sweep: 8192 exact comparisons");
    end else begin
      fail_count = fail_count + 1;
      $display("[FAIL] full sweep: %0d mismatches", bad);
    end

    //------------------------------------------------------------------
    // Test 3: physical range of the calibration in use
    //------------------------------------------------------------------
    // No exact figures: this only checks each channel covers a plausible
    // range for its sensor, which catches a mistyped constant.
    $display("--- Physical range of the channels in use ---");
    adc_in = 12'd0; #10;
    check_range("i_sc at count 0, +15 to +25 A",  i_sc_out,   32'sd15728640,  32'sd26214400);
    check_range("i_bat at count 0, +15 to +25 A", i_bat_out,  32'sd15728640,  32'sd26214400);
    check_range("v_bus at count 0, -2 to +2 V",   v_bus_out, -32'sd2097152,   32'sd2097152);
    check_range("v_sc at count 0, -2 to +2 V",    v_sc_out,  -32'sd2097152,   32'sd2097152);
    check_range("v_bat at count 0, -2 to +2 V",   v_bat_out, -32'sd2097152,   32'sd2097152);

    adc_in = 12'd4095; #10;
    check_range("i_sc at full scale, -25 to -10 A",   i_sc_out,  -32'sd26214400, -32'sd10485760);
    check_range("i_bat at full scale, -25 to -10 A",  i_bat_out, -32'sd26214400, -32'sd10485760);
    check_range("v_bus at full scale, +60 to +110 V", v_bus_out,  32'sd62914560,  32'sd115343360);
    check_range("v_sc at full scale, +20 to +45 V",   v_sc_out,   32'sd20971520,  32'sd47185920);
    check_range("v_bat at full scale, +20 to +45 V",  v_bat_out,  32'sd20971520,  32'sd47185920);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Scalers: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
