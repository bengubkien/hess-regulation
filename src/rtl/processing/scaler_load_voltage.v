//======================================================================
//
// @file       scaler_load_voltage.v
// @brief      Realiza la conversión de la medida cruda del ADC de la tensión
//             del bus de carga (Vbus) a un formato de punto fijo calibrado.
//
// @author     
// @date       2024-03-13
//
//
// @note       Este módulo fue generado automáticamente a partir de un modelo
//             de MATLAB/Simulink.
//
//======================================================================


//======================================================================
// @module    conversion_tension_carga
// @brief     Escala la tensión del bus de carga (Vbus) a un formato de punto fijo.
//
// @details
// Este módulo implementa una función de transferencia lineal para convertir
// el valor crudo de 12 bits del ADC en una representación de tensión física
// en formato de punto fijo con signo de 32 bits, con 20 bits fraccionarios
// (sfix32_En20).
//
// La operación matemática que realiza es:
// 	Vbus_salida = (Vbus_adc * Ganancia) + Offset
//
// Las constantes 'Ganancia' (Gain) y 'Offset' (Constant) son valores de
// punto fijo precalculados en el modelo de MATLAB/Simulink y representan
// la calibración del sensor de tensión del bus.
//
// @port      i_conv_Vbus - Entrada, 12-bit, Valor crudo del ADC para la tensión del bus (formato ufix12).
// @port      o_conv_Vbus - Salida,  32-bit, Tensión del bus escalada en punto fijo (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module conversion_tension_carga (
    i_conv_Vbus,
    o_conv_Vbus
);

  input [11:0] i_conv_Vbus;
  output signed [31:0] o_conv_Vbus;

  wire [23:0] Gain1_mul_temp;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;

  assign Gain1_mul_temp = 12'b101001111100 * i_conv_Vbus;
  assign Gain1_out1 = {5'b0, {Gain1_mul_temp, 3'b000}};
  assign Constant_out1 = 32'sb00000000000000010100000110011011;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign o_conv_Vbus = Sum1_out1;

endmodule 

