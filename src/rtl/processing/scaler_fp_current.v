//======================================================================
//
// @file       scaler_fp_current.v
// @brief      Realiza la conversión de la medida cruda del ADC de la corriente
//             de la fuente de potencia (FP) a un formato de punto fijo calibrado.
//
// @author     
// @date       2024-03-12
//
// @note       Este módulo fue generado automáticamente a partir de un modelo
//             de MATLAB/Simulink.
//
//======================================================================


//======================================================================
// @module    conversion_corriente_fp
// @brief     Escala la corriente de la fuente de potencia (FP) a un formato de punto fijo.
//
// @details
// Este módulo implementa una función de transferencia lineal para convertir
// el valor crudo de 12 bits del ADC en una representación de corriente física
// en formato de punto fijo con signo de 32 bits, con 20 bits fraccionarios
// (sfix32_En20). La corriente puede ser bidireccional.
//
// La operación matemática que realiza es:
// 	I_salida = (I_adc * Ganancia) + Offset
//
// Las constantes 'Ganancia' (Gain) y 'Offset' (Constant) son valores de
// punto fijo precalculados en el modelo de MATLAB/Simulink y representan
// la calibración del sensor de corriente.
//
// @port      i_conv_i - Entrada, 12-bit, Valor crudo del ADC para la corriente de la FP (formato ufix12).
// @port      o_conv_i - Salida,  32-bit, Corriente de la FP escalada en punto fijo (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module conversion_corriente_fp (
    i_conv_i,
    o_conv_i
);

  input [11:0] i_conv_i;
  output signed [31:0] o_conv_i;

  wire signed [12:0] Gain1_cast;
  wire signed [44:0] Gain1_mul_temp;
  wire signed [43:0] Gain1_cast_1;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;  

  assign Gain1_cast = {1'b0, i_conv_i};
  assign Gain1_mul_temp = 32'sb11111111111111111111110110110100 * Gain1_cast;
  assign Gain1_cast_1 = Gain1_mul_temp[43:0];
  assign Gain1_out1 = {Gain1_cast_1[27:0], 4'b0000};
  assign Constant_out1 = 32'sb00000001001100000010001100011011;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign o_conv_i = Sum1_out1;

endmodule

