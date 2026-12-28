/**
 * @file display_subsystem.v
 * @brief Drives the six DE10-Lite seven-segment displays (sign, 4 digits, unit).
 * @ingroup peripherals
 *
 * Selects one of eight signals via `mux_display`, autoscales via
 * `abs_sign_extractor`, splits the magnitude into four BCD digits, and drives
 * six `seg7_decoder` instances with autorange decimal points.
 *
 * @param clk                   Clock (`loop_clk`, 250 kHz).
 * @param display_select        3-bit signal selector (`SW[9:7]`).
 * @param unit_select           0 = 'A', 1 = 'U' (volts).
 * @param decimal_point_select  Drives `HEX0[7]` DP (active high input).
 * @param data_0..7             Eight signed inputs, `sfix32_En20`.
 * @param display_hex_0..5      Active-low segment + DP patterns.
 */

`timescale 1ns / 1ps

module display_subsystem (

    // Control inputs
    input       clk,
    input [2:0] display_select,
    input       unit_select,
    input       decimal_point_select,

    // Data inputs
    input signed [31:0] data_0,
    input signed [31:0] data_1,
    input signed [31:0] data_2,
    input signed [31:0] data_3,
    input signed [31:0] data_4,
    input signed [31:0] data_5,
    input signed [31:0] data_6,
    input signed [31:0] data_7,

    // Display outputs
    output [7:0] display_hex_0,
    output [7:0] display_hex_1,
    output [7:0] display_hex_2,
    output [7:0] display_hex_3,
    output [7:0] display_hex_4,
    output [7:0] display_hex_5
);

  // Internal signals
  wire signed [31:0] selected_data;  	// value chosen by the mux
  wire        [15:0] data_abs;  			// magnitude of the scaled value
  wire               data_sign;  		// sign, 1 when >= 0
  wire        [ 3:0] w_disp_sign_hex;  // hex code for the sign digit
  wire        [ 3:0] w_disp_unit_hex;  // hex code for the unit digit

  //------------------------------------------------------------------
  // Internal logic
  //------------------------------------------------------------------

  // 1. Select which variable to show.
  mux_display MUX_DISPLAY (
      .clk(clk),
      .select(display_select),
      .data_1(data_0),
      .data_2(data_1),
      .data_3(data_2),
      .data_4(data_3),
      .data_5(data_4),
      .data_6(data_5),
      .data_7(data_6),
      .data_8(data_7),
      .data_selected(selected_data)
  );

  // 2. Format it: scale, then split magnitude and sign.
  abs_sign_extractor ABS_SIGN_EXTRACTOR (
      .clk(clk),
      .data_signed(selected_data),
      .data_abs(data_abs),
      .data_sign(data_sign)
  );

  // 3. Hex codes for the sign and unit digits.
  // The sign digit is '-' when negative, blank otherwise.
  assign w_disp_sign_hex = (data_sign) ? 4'hE : 4'hF;
  // The unit digit is 'U' for volts when selected, 'A' otherwise.
  assign w_disp_unit_hex = (unit_select) ? 4'hB : 4'hA;

  // 4. Split the magnitude into BCD digits and drive the decoders.
  seg7_decoder DECODER_DIGIT_3 (  // thousands
      .clk(clk),
      .hex_digit((data_abs >> 4) / 1000),
      .seg7_digit(display_hex_4[6:0])
  );

  seg7_decoder DECODER_DIGIT_2 (  // hundreds
      .clk(clk),
      .hex_digit(((data_abs >> 4) / 100) % 10),
      .seg7_digit(display_hex_3[6:0])
  );

  seg7_decoder DECODER_DIGIT_1 (  // tens
      .clk(clk),
      .hex_digit(((data_abs >> 4) / 10) % 10),
      .seg7_digit(display_hex_2[6:0])
  );

  seg7_decoder DECODER_DIGIT_0 (  // units
      .clk(clk),
      .hex_digit((data_abs >> 4) % 10),
      .seg7_digit(display_hex_1[6:0])
  );

  seg7_decoder DECODER_SIGN (  // Sign digit
      .clk(clk),
      .hex_digit(w_disp_sign_hex),
      .seg7_digit(display_hex_5[6:0])
  );

  seg7_decoder DECODER_UNIT (  // Unit digit
      .clk(clk),
      .hex_digit(w_disp_unit_hex),
      .seg7_digit(display_hex_0[6:0])
  );

  // 5. Decimal points. DP is bit 7, active low.
  assign display_hex_5[7] = 1'b1;  // sign digit DP always off
  assign display_hex_4[7] = 1'b1;  // thousands DP always off
  // DP between hundreds and tens, on for values below 100
  assign display_hex_3[7] = (selected_data < $signed({16'sd100, 16'sd0})) ? 1'b0 : 1'b1;
  // DP between tens and units, on for values at or above 100
  assign display_hex_2[7] = (selected_data >= $signed({16'sd100, 16'sd0})) ? 1'b0 : 1'b1;
  assign display_hex_1[7] = 1'b1;  // units DP always off
  // unit digit DP follows the switch
  assign display_hex_0[7] = ~decimal_point_select;

endmodule
