//======================================================================
//
// @file       scaler_sc_voltage.v
// @brief      Módulo para escalar el valor del ADC de la tensión del supercapacitor.
//
// @author     
// @date       2023-10-27
//
// @note       Este archivo fue generado originalmente por MATLAB 9.10 y HDL Coder 3.18.
//
//======================================================================


//======================================================================
// @module    scaler_sc_voltage
// @brief     Convierte un valor de 12 bits del ADC a una tensión en formato de punto fijo.
//
// @details
// Este módulo implementa una función de transferencia lineal (y = mx + b) para
// convertir el valor entero sin signo de 12 bits proveniente del ADC a un valor
// físico de tensión. El resultado es un número en formato de punto fijo con signo
// de 32 bits, con 20 bits para la parte fraccionaria (sfix32_En20 o Q11.20).
//
// La ecuación de escalado implementada es:
// 	V_out = (Ganancia * ADC_in) + Offset
//
// Las constantes de ganancia y offset están pre-calculadas y codificadas en el
// hardware. Estos valores se derivan del modelo del sistema en MATLAB/Simulink
// y corresponden a la caracterización del circuito de acondicionamiento de la
// señal del sensor de tensión del supercapacitor.
//
// @port      i_adc_raw_value  - Entrada, 12-bit, Valor crudo (sin signo) del canal del ADC
//                               que mide la tensión del supercapacitor (0 a 4095).
// @port      o_voltage_scaled - Salida,  32-bit, Tensión escalada en formato de punto fijo
//                               con signo sfix32_En20 (Q11.20).
//======================================================================

`timescale 1 ns / 1 ns

module conversion_tension_sc (
    i_conv_Vsc,
    o_conv_Vsc
);

  input [11:0] i_conv_Vsc;
  output signed [31:0] o_conv_Vsc;

  wire [23:0] Gain1_mul_temp;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;

  assign Gain1_mul_temp = 12'b111101001010 * i_conv_Vsc;
  assign Gain1_out1 = {7'b0, {Gain1_mul_temp, 1'b0}};
  assign Constant_out1 = 32'sb11111111111110111110101111101111;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign o_conv_Vsc = Sum1_out1;

endmodule

