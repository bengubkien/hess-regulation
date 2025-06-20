//======================================================================
//
// @file       scaler_bat_voltage.v
// @brief      Realiza la conversión de la medida cruda del ADC de la tensión
//             de la batería (BAT) a un formato de punto fijo calibrado.
//
// @author     
// @date       2023-10-27
//
// @note       Este módulo fue generado automáticamente a partir de un modelo
//             de MATLAB/Simulink.
//
//======================================================================


//======================================================================
// @module    conversion_tension_bat
// @brief     Escala la tensión de la batería (BAT) a un formato de punto fijo.
//
// @details
// Este módulo implementa una función de transferencia lineal para convertir
// el valor crudo de 12 bits del ADC en una representación de tensión física
// en formato de punto fijo con signo de 32 bits, con 20 bits fraccionarios
// (sfix32_En20).
//
// La operación matemática que realiza es:
// 	Vbat_salida = (Vbat_adc * Ganancia) + Offset
//
// Las constantes 'Ganancia' (Gain) y 'Offset' (Constant) son valores de
// punto fijo precalculados en el modelo de MATLAB/Simulink y representan
// la calibración del sensor de tensión de la batería.
//
// @port      i_conv_bat - Entrada, 12-bit, Valor crudo del ADC para la tensión de la batería (formato ufix12).
// @port      o_conv_bat - Salida,  32-bit, Tensión de la batería escalada en punto fijo (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module conversion_tension_bat (
    i_conv_bat,
    o_conv_bat
);

  input [11:0] i_conv_bat;
  output signed [31:0] o_conv_bat;

  wire [23:0] Gain1_mul_temp;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;
  
  assign Gain1_mul_temp = 12'b111110000001 * i_conv_bat;
  assign Gain1_out1 = {7'b0, {Gain1_mul_temp, 1'b0}};
  assign Constant_out1 = 32'sb11111111111111110001100011100011;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign o_conv_bat = Sum1_out1;

endmodule

