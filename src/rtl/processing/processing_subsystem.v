/**
 * @file processing_subsystem.v
 * @brief Scales and low-pass filters all five analog ADC channels.
 * @ingroup processing
 *
 * Converts raw 12-bit ADC counts to physical amps/volts (`sfix32_En20`) via
 * per-channel `adc_scaler` instances, then smooths each channel with an
 * `iir_filter` (fc = 1.5 kHz at 250 kHz).
 *
 * @param clk              Filter clock (`loop_clk`, 250 kHz).
 * @param reset_n          Active-low reset for the IIR filters.
 * @param adc_ch_1..5_raw  Raw 12-bit counts: i_sc, v_bus, i_bat, v_sc, v_bat.
 * @param *_filtered       Scaled and filtered measurements, `sfix32_En20`.
 */

`timescale 1ns / 1ps

module processing_subsystem (
    input                clk,
    input                reset_n,
    input         [11:0] adc_ch_1_raw,    // i_sc
    input         [11:0] adc_ch_2_raw,    // v_bus
    input         [11:0] adc_ch_3_raw,    // i_bat
    input         [11:0] adc_ch_4_raw,    // v_sc
    input         [11:0] adc_ch_5_raw,    // v_bat
    output signed [31:0] i_sc_filtered,
    output signed [31:0] v_bus_filtered,
    output signed [31:0] i_bat_filtered,
    output signed [31:0] v_sc_filtered,
    output signed [31:0] v_bat_filtered
);

  // Internal signals: outputs of the scaling stage
  wire signed [31:0] i_sc_scaled;
  wire signed [31:0] v_bus_scaled;
  wire signed [31:0] i_bat_scaled;
  wire signed [31:0] v_sc_scaled;
  wire signed [31:0] v_bat_scaled;

  //--------------------------------------------------------------------
  // Stage 1: scaling, ADC counts to fixed point
  //--------------------------------------------------------------------
  // Calibration line per channel: value = GAIN * count + OFFSET, both in
  // sfix32_En20. The current channels have a negative slope because the sensor
  // is inverted and gives its positive full scale at a low count.
  //
  //   channel  slope              intercept     recalibrated
  //   i_sc     -9.0179e-3 A/count  +19.0686 A   2026-08-18
  //   v_bus     2.0462e-2 V/count  + 0.8624 V   2026-08-18
  //   i_bat    -9.0714e-3 A/count  +19.0875 A   2026-08-24
  //   v_sc      7.3719e-3 V/count  + 0.4516 V   2026-07-02
  //   v_bat     7.3957e-3 V/count  - 0.0823 V   2026-08-25
  //
  // These must match hess-gui/gui/calibration.py, where
  // COEFF = GAIN/2^20 and OFFSET_py = OFFSET/2^20.
  localparam signed [31:0] GAIN_I_SC  = -32'sd9456;
  localparam signed [31:0] OFF_I_SC   =  32'sd19994879;
  localparam signed [31:0] GAIN_V_BUS =  32'sd21456;
  localparam signed [31:0] OFF_V_BUS  =  32'sd904320;
  localparam signed [31:0] GAIN_I_BAT = -32'sd9512;
  localparam signed [31:0] OFF_I_BAT  =  32'sd20014668;
  localparam signed [31:0] GAIN_V_SC  =  32'sd7730;
  localparam signed [31:0] OFF_V_SC   =  32'sd473560;
  localparam signed [31:0] GAIN_V_BAT =  32'sd7755;
  localparam signed [31:0] OFF_V_BAT  = -32'sd86298;

  // Channel 1: supercapacitor current
  adc_scaler #(.GAIN(GAIN_I_SC), .OFFSET(OFF_I_SC)) SCALER_I_SC_INST (
      .adc_raw(adc_ch_1_raw), .scaled(i_sc_scaled)
  );

  // Channel 2: bus voltage
  adc_scaler #(.GAIN(GAIN_V_BUS), .OFFSET(OFF_V_BUS)) SCALER_V_BUS_INST (
      .adc_raw(adc_ch_2_raw), .scaled(v_bus_scaled)
  );

  // Channel 3: battery current
  adc_scaler #(.GAIN(GAIN_I_BAT), .OFFSET(OFF_I_BAT)) SCALER_I_BAT_INST (
      .adc_raw(adc_ch_3_raw), .scaled(i_bat_scaled)
  );

  // Channel 4: supercapacitor voltage
  adc_scaler #(.GAIN(GAIN_V_SC), .OFFSET(OFF_V_SC)) SCALER_V_SC_INST (
      .adc_raw(adc_ch_4_raw), .scaled(v_sc_scaled)
  );

  // Channel 5: battery voltage
  adc_scaler #(.GAIN(GAIN_V_BAT), .OFFSET(OFF_V_BAT)) SCALER_V_BAT_INST (
      .adc_raw(adc_ch_5_raw), .scaled(v_bat_scaled)
  );

  //--------------------------------------------------------------------
  // Stage 2: digital filtering
  //--------------------------------------------------------------------

  iir_filter FILTER_I_SC_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(i_sc_scaled),
      .filtered_signal(i_sc_filtered)
  );

  iir_filter FILTER_V_BUS_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_bus_scaled),
      .filtered_signal(v_bus_filtered)
  );

  iir_filter FILTER_I_BAT_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(i_bat_scaled),
      .filtered_signal(i_bat_filtered)
  );

  iir_filter FILTER_V_SC_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_sc_scaled),
      .filtered_signal(v_sc_filtered)
  );

  iir_filter FILTER_V_BAT_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_bat_scaled),
      .filtered_signal(v_bat_filtered)
  );

endmodule
