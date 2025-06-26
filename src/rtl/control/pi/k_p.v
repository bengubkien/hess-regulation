//======================================================================
//
// @file       gs_k_p.v
// @brief      Calcula la ganancia proporcional (Kp) dinámicamente como una
//             función de la corriente del inductor.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo es puramente combinacional e implementa una función
//             polinómica para la planificación de ganancias.
//
//======================================================================


//======================================================================
// @module    Kp
// @brief     Calculador de ganancia proporcional (Kp) para Gain Scheduling.
//
// @details
// Este módulo forma parte de un sistema de Planificación de Ganancias (Gain
// Scheduling). Su función es calcular un valor para la ganancia proporcional
// `Kp` que se adapta dinámicamente al punto de operación del sistema.
//
// La entrada `inductor_current` (la corriente del inductor) actúa como la variable de
// planificación. El módulo implementa una función polinómica de segundo orden
// para calcular la ganancia `Kp` correspondiente:
//
//   Kp = C1 * (inductor_current)^2 + C2 * |inductor_current| + C3
//
// Donde C1, C2 y C3 son constantes precalculadas en el modelo de MATLAB/Simulink
// y están representadas por las constantes "mágicas" en el código.
//
// - `Gain_out1` representa el término cuadrático (C1 * inductor_current^2).
// - `Gain1_out1` representa el término lineal (C2 * |inductor_current|).
// - `Constant_out1` representa el término independiente (C3).
//
// El módulo es puramente combinacional, por lo que la salida `proportional_gain` se
// actualiza instantáneamente con cualquier cambio en la entrada.
//
// @port      inductor_current 	  - Entrada, 32-bit, Variable de planificación (corriente del inductor) en formato sfix32_En20.
// @port      proportional_gain    - Salida,  32-bit, Ganancia proporcional Kp calculada, en formato sfix32_En20.
//======================================================================

`timescale 1 ns / 1 ns

module proportional_gain (
    inductor_current,
    proportional_gain
);


  // Puertos de entrada
  input signed [31:0] inductor_current;

  // Puertos de salida
  output signed [31:0] proportional_gain;

  //------------------------------------------------------------------
  // Señales internas (términos del polinomio)
  //------------------------------------------------------------------
  // Término cuadrático: C1 * inductor_current^2 
  wire signed [63:0] multiplier_mul_temp;  // inductor_current * inductor_current
  wire signed [31:0] Exp_out1;  // (inductor_current)^2, saturado y ajustado en formato
  wire signed [63:0] Gain_mul_temp;  // C1 * (inductor_current)^2
  wire signed [31:0] Gain_out1;  // Término cuadrático final

  // Término lineal: C2 * |inductor_current|
  wire signed [32:0] Abs_y;  // Valor absoluto de inductor_current
  wire signed [32:0] Abs_cast;
  wire signed [31:0] Abs_out1;
  wire signed [63:0] Gain1_mul_temp;  // C2 * |inductor_current|
  wire signed [31:0] Gain1_out1;  // Término lineal final

  // Término constante y suma final
  wire signed [31:0] Sum1_stage2_add_temp;  // Suma de términos cuadrático y lineal
  wire signed [32:0] Sum1_op_stage1;
  wire signed [31:0] Constant_out1;  // Constante C3
  wire signed [31:0] Sum1_stage3_add_cast;
  wire signed [31:0] Sum1_out1;  // Resultado final: C1*x^2 + C2*|x| + C3

  //------------------------------------------------------------------
  // Lógica del cálculo polinómico
  //------------------------------------------------------------------

  // 1. Cálculo del término cuadrático: C1 * (inductor_current)^2
  assign multiplier_mul_temp = inductor_current * inductor_current;

  // Saturación y ajuste de formato de (inductor_current)^2
  assign Exp_out1 = ((multiplier_mul_temp[63] == 1'b0) && (multiplier_mul_temp[62:51] != 12'b000000000000) ? 32'sb01111111111111111111111111111111 :
              ((multiplier_mul_temp[63] == 1'b1) && (multiplier_mul_temp[62:51] != 12'b111111111111) ? 32'sb10000000000000000000000000000000 :
              $signed(
      multiplier_mul_temp[51:20]
  )));

  // Multiplicación por la constante C1 (0x68068068)
  assign Gain_mul_temp = 32'sb01101000000001101000000001101000 * Exp_out1;

  // Ajuste de formato del término cuadrático  
  assign Gain_out1 = {{7{Gain_mul_temp[63]}}, Gain_mul_temp[63:39]};

  // 2. Cálculo del término lineal: C2 * |inductor_current|
  // Calcula el valor absoluto de la entrada
  assign Abs_cast = {inductor_current[31], inductor_current};
  assign Abs_y = (inductor_current < 32'sb00000000000000000000000000000000 ?  - (Abs_cast) :
              {inductor_current[31], inductor_current});
  assign Abs_out1 = Abs_y[31:0];

  // Multiplicación por la constante C2 (0xA2DD6109)
  assign Gain1_mul_temp = 32'sb10100010110111010110000100001001 * Abs_out1;

  // Ajuste de formato del término lineal
  assign Gain1_out1 = {{2{Gain1_mul_temp[63]}}, Gain1_mul_temp[63:34]};

  // 3. Suma de los términos y adición de la constante C3
  assign Sum1_stage2_add_temp = Gain_out1 + Gain1_out1;  // (C1*x^2) + (C2*|x|)
  assign Sum1_op_stage1 = {Sum1_stage2_add_temp[31], Sum1_stage2_add_temp};

  // Constante C3 (0x002A994F)
  assign Constant_out1 = 32'sb00000000001010101001100101001111;
  assign Sum1_stage3_add_cast = Sum1_op_stage1[31:0];
  assign Sum1_out1 = Sum1_stage3_add_cast + Constant_out1;  // Resultado final

  // 4. Asignación a la salida
  assign proportional_gain = Sum1_out1;

endmodule

