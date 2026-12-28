/**
 * @defgroup top Top-Level
 * @brief DE10-Lite top-level pinout, clocks, and subsystem wiring.
 *
 * @defgroup acquisition Acquisition
 * @brief Modular ADC command sequencer and response demultiplexer.
 *
 * @defgroup processing Signal Processing
 * @brief Affine ADC calibration scaling and first-order IIR filtering.
 *
 * @defgroup control Control
 * @brief Cascaded PI, super-twisting sliding mode, feedforward, and decoupling.
 *
 * @defgroup communication Communication
 * @brief UART framing, CRC-16/MODBUS register bank, and KLV telemetry.
 *
 * @defgroup peripherals Peripherals
 * @brief Complementary PWM drivers and seven-segment display pipeline.
 *
 * @defgroup utils Utilities
 * @brief Power-on reset controller and fixed-point arithmetic utilities.
 */

/**
 * @file boost.v
 * @brief Top-level module for the dual-boost hybrid energy storage firmware.
 * @ingroup top
 *
 * Connects acquisition, scaling/filtering, runtime-selectable PI/STC control,
 * complementary PWM, UART/KLV telemetry, and seven-segment display on a
 * Terasic DE10-Lite (MAX 10).
 *
 * Clocks: 50 MHz crystal (`MAX10_CLK1_50`) for UART and reset; `clk_generator`
 * PLL for 81.94 MHz `pwm_clk` and 250 kHz `loop_clk`; internal 25 MHz / 10 MHz
 * ADC PLL inside `adc_qsys`.
 *
 * @param MAX10_CLK1_50  50 MHz crystal clock input.
 * @param HEX0..HEX5     Seven-segment displays (active low, bit 7 = DP).
 * @param KEY            Push buttons (`KEY[1]` = manual reset, active low).
 * @param LEDR           Board LEDs (`LEDR[6]` = PWM 1 active, `LEDR[7]` = PWM 2).
 * @param SW             Switches (`SW[1:0]` = PWM enables, `SW[9:7]` = display).
 * @param ARDUINO_IO     `[13:10]` = PWM2H/2L/1H/1L, `[1]` = UART TX, `[0]` = RX.
 */

module boost (

    // Clock
    input MAX10_CLK1_50,

    // Seven-segment displays
    output [7:0] HEX0,
    output [7:0] HEX1,
    output [7:0] HEX2,
    output [7:0] HEX3,
    output [7:0] HEX4,
    output [7:0] HEX5,

    // Push buttons
    input [1:0] KEY,

    // LEDs
    output [9:0] LEDR,

    // Switches
    input [9:0] SW,

    // Arduino
    inout [15:0] ARDUINO_IO
);

  // Clocks and reset
  wire pwm_clk;    // PWM counter clock.
  wire loop_clk;   // Control loop clock.
  wire reset_n;    // System reset, active low, long. See reset_controller.
  wire pll_reset;  // PLL reset, active high, short.

  // Filtered measurements
  wire signed [31:0] i_sc;
  wire signed [31:0] i_bat;
  wire signed [31:0] v_sc;
  wire signed [31:0] v_bat;
  wire signed [31:0] v_bus;

  // References
  wire signed [31:0] i_sc_ref;
  wire signed [31:0] i_bat_ref;
  wire signed [31:0] v_sc_ref;
  wire signed [31:0] v_bus_ref;

  // Duty cycles from the control subsystem.
  wire        [11:0] d_1;
  wire        [11:0] d_2;

  // Current references the inner loops actually use, for the display. They
  // differ from the external ones when the cascade is on.
  wire signed [31:0] isc_ref_display;
  wire signed [31:0] ibat_ref_display;

  // Control configuration, written over UART. See README.md.
  wire        [15:0] control_config;

  // Raw ADC channels
  wire        [11:0] adc_channel_1;
  wire        [11:0] adc_channel_2;
  wire        [11:0] adc_channel_3;
  wire        [11:0] adc_channel_4;
  wire        [11:0] adc_channel_5;

  //-------------------------------------------------------
  // Reset
  //-------------------------------------------------------

  reset_controller RESET_CONTROLLER_INST (
    .clk(MAX10_CLK1_50),
    .manual_reset(KEY[1]),
    .pll_reset(pll_reset),
    .reset_n(reset_n)
);

  //-------------------------------------------------------
  // Clocks
  //-------------------------------------------------------

  // The PLL gets its own short reset. It cannot share the system one, which
  // stays low well past PLL lock: holding the PLL that long would leave the
  // loop domain without a clock to see its own reset. See reset_controller.v.
  clk_generator CLK_GENERATOR_INST (
      .clk(MAX10_CLK1_50),
      .reset(pll_reset),
      .pwm_clk(pwm_clk),
      .loop_clk(loop_clk)
  );

  //-------------------------------------------------------
  // Acquisition
  //-------------------------------------------------------

  acquisition_subsystem ACQUISITION_SUBSYSTEM_INST (
      .clk(MAX10_CLK1_50),
      .reset_n(reset_n),
      .sampling_clk(),
      .adc_channel_1(adc_channel_1),
      .adc_channel_2(adc_channel_2),
      .adc_channel_3(adc_channel_3),
      .adc_channel_4(adc_channel_4),
      .adc_channel_5(adc_channel_5)
  );

  //-------------------------------------------------------
  // Scaling and filtering
  //-------------------------------------------------------

  processing_subsystem PROCESSING_SUBSYSTEM_INST (
      .clk           (loop_clk),
      .reset_n       (reset_n),
      .adc_ch_1_raw  (adc_channel_1),  // i_sc
      .adc_ch_2_raw  (adc_channel_2),  // v_bus
      .adc_ch_3_raw  (adc_channel_3),  // i_bat
      .adc_ch_4_raw  (adc_channel_4),  // v_sc
      .adc_ch_5_raw  (adc_channel_5),  // v_bat
      .i_sc_filtered (i_sc),
      .v_bus_filtered(v_bus),
      .i_bat_filtered(i_bat),
      .v_sc_filtered (v_sc),
      .v_bat_filtered(v_bat)
  );

  //-------------------------------------------------------
  // Control
  //-------------------------------------------------------

  // Super-twisting gains, from registers 0x20-0x23.
  wire signed [31:0] lambda_sc ;
  wire signed [31:0] alpha_sc  ;
  wire signed [31:0] lambda_bat;
  wire signed [31:0] alpha_bat ;

  // The gains actually in use, published at 0x24-0x27 so the host can watch
  // the adaptive law move.
  wire signed [31:0] lambda_sc_live ;
  wire signed [31:0] alpha_sc_live  ;
  wire signed [31:0] lambda_bat_live;
  wire signed [31:0] alpha_bat_live ;

  // Sliding surfaces, for telemetry. Zero when the STC branch is off.
  wire signed [31:0] s_1_live;
  wire signed [31:0] s_2_live;

  control_subsystem CONTROL_SUBSYSTEM_INST (
      // Clock and configuration
      .clk(loop_clk),
      .reset_n(reset_n),
      .control_config(control_config),

      // PWM switches, so no controller integrates against a stage that is
      // not switching. Passed raw; control_subsystem synchronises them.
      .pwm_enable(SW[1:0]),

      // Gains in, registers 0x20-0x23
      .lambda_sc (lambda_sc ),
      .alpha_sc  (alpha_sc  ),
      .lambda_bat(lambda_bat),
      .alpha_bat (alpha_bat ),

      // Gains in use, out to registers 0x24-0x27
      .lambda_sc_live (lambda_sc_live ),
      .alpha_sc_live  (alpha_sc_live  ),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live (alpha_bat_live ),

      // Measurements
      .i_sc (i_sc),
      .i_bat(i_bat),
      .v_sc (v_sc),
      .v_bat(v_bat),
      .v_bus(v_bus),

      // References
      .i_sc_ref (i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref (v_sc_ref),
      .v_bus_ref(v_bus_ref),

      // Duty cycles
      .d_1(d_1),
      .d_2(d_2),

      // Surfaces, out to telemetry
      .s_1_live(s_1_live),
      .s_2_live(s_2_live),

      // For the display
      .isc_ref_display (isc_ref_display),
      .ibat_ref_display(ibat_ref_display)
  );


  //-------------------------------------------------------
  // PWM
  //-------------------------------------------------------

  pwm_subsystem PWM_SUBSYSTEM_INST (
      .duty_clk(loop_clk),
      .reset_n(reset_n),
      .pwm_clk(pwm_clk),
      .duty_cycle_1(d_1),
      .duty_cycle_2(d_2),
      .pwm_1_enable(SW[0]),
      .pwm_2_enable(SW[1]),
      .pwm_1_active_led(LEDR[6]),
      .pwm_2_active_led(LEDR[7]),
      .pwm_2_low(ARDUINO_IO[12]),
      .pwm_2_high(ARDUINO_IO[13]),
      .pwm_1_low(ARDUINO_IO[10]),
      .pwm_1_high(ARDUINO_IO[11])
  );


  //-------------------------------------------------------
  // Communication
  //-------------------------------------------------------

  communication_subsystem COMMUNICATION_SUBSYSTEM_INST (
      // Clock and configuration
      .clk(MAX10_CLK1_50),
      .loop_clk(loop_clk),
      // Always on: this is the only way the control gets configured, so
      // disabling it would leave the board with no way to be operated.
      .enable(1'b1),

      // UART pins
      .uart_rx_pin(ARDUINO_IO[0]),
      .uart_tx_pin(ARDUINO_IO[1]),

      // Raw channels to transmit
      .adc_channel_1(adc_channel_1),
      .adc_channel_2(adc_channel_2),
      .adc_channel_3(adc_channel_3),
      .adc_channel_4(adc_channel_4),
      .adc_channel_5(adc_channel_5),

      // Internal control variables, for selectable telemetry
      .s_1_live(s_1_live),
      .s_2_live(s_2_live),
      .d_1(d_1),
      .d_2(d_2),

      // PWM switches, published in the status register
      .pwm_enable(SW[1:0]),

      // Decoded references
      .i_sc_ref (i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref (v_sc_ref),
      .v_bus_ref(v_bus_ref),

      // Decoded gains
      .lambda_sc (lambda_sc ),
      .alpha_sc  (alpha_sc  ),
      .lambda_bat(lambda_bat),
      .alpha_bat (alpha_bat ),

      // Gains in use, for registers 0x24-0x27
      .lambda_sc_live (lambda_sc_live ),
      .alpha_sc_live  (alpha_sc_live  ),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live (alpha_bat_live ),

      // Decoded configuration
      .control_config(control_config)
  );

  //-------------------------------------------------------
  // Display
  //-------------------------------------------------------

  display_subsystem DISPLAY_SUBSYSTEM_INST (
      .clk(loop_clk),
      .display_select(SW[9:7]),
      .unit_select(SW[8]),
      .decimal_point_select(SW[7]),
      .data_0(i_bat),
      .data_1(ibat_ref_display),
      .data_2(v_sc),
      .data_3(v_sc_ref),
      .data_4(i_sc),
      .data_5(isc_ref_display),
      .data_6(v_bus),
      .data_7(v_bus_ref),
      .display_hex_0(HEX0),
      .display_hex_1(HEX1),
      .display_hex_2(HEX2),
      .display_hex_3(HEX3),
      .display_hex_4(HEX4),
      .display_hex_5(HEX5)
  );

  // Only LEDR[7:6] are used, driven by pwm_subsystem. The rest are tied to 0
  // explicitly rather than left undriven.
  assign LEDR[9:8] = 2'b0;
  assign LEDR[5:0] = 6'b0;

endmodule
