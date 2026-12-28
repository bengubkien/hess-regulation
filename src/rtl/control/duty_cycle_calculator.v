/**
 * @file duty_cycle_calculator.v
 * @brief Combines feedforward and feedback duty components with 90% clamp.
 * @ingroup control
 *
 * Aligns `duty_cycle_ff` (`ufix12_En12`) and `duty_cycle_fb` (`sfix21_En20`),
 * sums `D = D_ff + D_fb`, scales to 12 bits, and saturates to `[0, 90%]` to
 * protect the boost power stage. Combinational (originally from Simulink).
 *
 * @param duty_cycle_ff     Feedforward duty component, `ufix12_En12`.
 * @param duty_cycle_fb     Feedback duty component, `sfix21_En20`.
 * @param duty_cycle_final  Clamped final duty command, `ufix12` (0..3686).
 */

`timescale 1 ns / 1 ns

module duty_cycle_calculator (
    duty_cycle_ff,
    duty_cycle_fb,
    duty_cycle_final
);

  input [11:0] duty_cycle_ff;  // ufix12_En12
  input signed [20:0] duty_cycle_fb;  // sfix21_En20
  output [11:0] duty_cycle_final;  // ufix12

  // Internal signals
  wire signed [31:0] Sum8_add_cast;  // sfix32_En20
  wire signed [31:0] Sum8_add_cast_1;  // sfix32_En20
  wire signed [31:0] Sum8_out1;  // sfix32_En20
  wire signed [63:0] Gain_out1;  // sfix64_En39
  wire [11:0] dtc_out;  // ufix12
  wire [11:0] Saturation2_out1;  // ufix12

  //------------------------------------------------------------------
  // Duty cycle assembly
  //------------------------------------------------------------------

  // 1. Align the fixed-point formats. Feedforward ufix12_En12 to sfix32_En20.
  assign Sum8_add_cast = {12'b0, {duty_cycle_ff, 8'b00000000}};
  // Sign-extend the feedback input to 32 bits.
  assign Sum8_add_cast_1 = {{11{duty_cycle_fb[20]}}, duty_cycle_fb};

  // 2. Add the two components.
  assign Sum8_out1 = Sum8_add_cast + Sum8_add_cast_1;


  // 3. Scale into the PWM range.
  assign Gain_out1 = 32'sb01111111111110000000000000000000 * Sum8_out1;


  // 4. To 12 bits, saturating at 0 and 4095.
  assign dtc_out = ((Gain_out1[63] == 1'b0) && (Gain_out1[62:51] != 12'b000000000000) ? 12'b111111111111 :
              (Gain_out1[63] == 1'b1 ? 12'b000000000000 :
              Gain_out1[50:39]));


  // 5. Clamp to 12'hE66 (3686, about 90 %) to protect the power stage.
  assign Saturation2_out1 = (dtc_out > 12'b111001100110 ? 12'b111001100110 : dtc_out);


  assign duty_cycle_final = Saturation2_out1;

endmodule

