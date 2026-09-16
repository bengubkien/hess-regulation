// Proportional gain for gain scheduling, computed from the inductor current.
//
//   Kp = C1 * i^2 + C2 * |i| + C3
//
// The scheduling variable is the inductor current. C1, C2 and C3 were computed
// in the Simulink model and appear here as the magic constants.
//
// Combinational. Originally generated from Simulink.
//
//   inductor_current  Scheduling variable, sfix32_En20.
//   proportional_gain  Computed gain, sfix32_En20.

`timescale 1 ns / 1 ns

module proportional_gain (
    inductor_current,
    proportional_gain
);


  // Inputs
  input signed [31:0] inductor_current;

  // Outputs
  output signed [31:0] proportional_gain;

  //------------------------------------------------------------------
  // Internal signals: the polynomial terms
  //------------------------------------------------------------------
  // Quadratic term: C1 * i^2
  wire signed [63:0] multiplier_mul_temp;  // inductor_current * inductor_current
  wire signed [31:0] Exp_out1;  // i^2, saturated and reformatted
  wire signed [63:0] Gain_mul_temp;  // C1 * (inductor_current)^2
  wire signed [31:0] Gain_out1;  // final quadratic term

  // Linear term: C2 * |i|
  wire signed [32:0] Abs_y;  // |i|
  wire signed [32:0] Abs_cast;
  wire signed [31:0] Abs_out1;
  wire signed [63:0] Gain1_mul_temp;  // C2 * |inductor_current|
  wire signed [31:0] Gain1_out1;  // final linear term

  // Constant term and final sum
  wire signed [31:0] Sum1_stage2_add_temp;  // quadratic + linear
  wire signed [32:0] Sum1_op_stage1;
  wire signed [31:0] Constant_out1;  // constant C3
  wire signed [31:0] Sum1_stage3_add_cast;
  wire signed [31:0] Sum1_out1;  // result: C1*x^2 + C2*|x| + C3

  //------------------------------------------------------------------
  // Polynomial evaluation
  //------------------------------------------------------------------

  // 1. Quadratic term: C1 * i^2
  assign multiplier_mul_temp = inductor_current * inductor_current;

  // Saturate and reformat i^2
  assign Exp_out1 = ((multiplier_mul_temp[63] == 1'b0) && (multiplier_mul_temp[62:51] != 12'b000000000000) ? 32'sb01111111111111111111111111111111 :
              ((multiplier_mul_temp[63] == 1'b1) && (multiplier_mul_temp[62:51] != 12'b111111111111) ? 32'sb10000000000000000000000000000000 :
              $signed(
      multiplier_mul_temp[51:20]
  )));

  // Multiply by C1
  assign Gain_mul_temp = 32'sb01101000000001101000000001101000 * Exp_out1;

  // Reformat the quadratic term
  assign Gain_out1 = {{7{Gain_mul_temp[63]}}, Gain_mul_temp[63:39]};

  // 2. Linear term: C2 * |i|
  assign Abs_cast = {inductor_current[31], inductor_current};
  assign Abs_y = (inductor_current < 32'sb00000000000000000000000000000000 ?  - (Abs_cast) :
              {inductor_current[31], inductor_current});
  assign Abs_out1 = Abs_y[31:0];

  // Multiply by C2
  assign Gain1_mul_temp = 32'sb10100010110111010110000100001001 * Abs_out1;

  // Reformat the linear term
  assign Gain1_out1 = {{2{Gain1_mul_temp[63]}}, Gain1_mul_temp[63:34]};

  // 3. Sum the terms and add C3
  assign Sum1_stage2_add_temp = Gain_out1 + Gain1_out1;  // (C1*x^2) + (C2*|x|)
  assign Sum1_op_stage1 = {Sum1_stage2_add_temp[31], Sum1_stage2_add_temp};

  // constant C3 (0x002A994F)
  assign Constant_out1 = 32'sb00000000001010101001100101001111;
  assign Sum1_stage3_add_cast = Sum1_op_stage1[31:0];
  assign Sum1_out1 = Sum1_stage3_add_cast + Constant_out1;  // result

  assign proportional_gain = Sum1_out1;

endmodule

