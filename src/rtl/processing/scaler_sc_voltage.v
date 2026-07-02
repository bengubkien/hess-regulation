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
// @port      v_sc_raw  	- Entrada, 12-bit, Valor crudo (sin signo) del canal del ADC
//                           que mide la tensión del supercapacitor (0 a 4095).
// @port      v_sc_scaled 	- Salida,  32-bit, Tensión escalada en formato de punto fijo
//                           con signo sfix32_En20 (Q11.20).
//======================================================================

`timescale 1 ns / 1 ns

module scaler_sc_voltage (
    v_sc_raw,
    v_sc_scaled
);

  input [11:0] v_sc_raw;
  output signed [31:0] v_sc_scaled;

  wire [23:0] Gain1_mul_temp;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;

  // Recalibrado 2026-07-02 contra mediciones de referencia (ver "Measurement errors.txt"):
  // Ganancia = 2*3865/2^20 = 7.3719e-3 V/cuenta, Offset = 473560/2^20 = +0.45162 V.
  assign Gain1_mul_temp = 12'b111100011001 * v_sc_raw;
  assign Gain1_out1 = {7'b0, {Gain1_mul_temp, 1'b0}};
  assign Constant_out1 = 32'sb00000000000001110011100111011000;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign v_sc_scaled = Sum1_out1;

endmodule

