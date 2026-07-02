//======================================================================
//
// @file       scaler_load_voltage.v
// @brief      Realiza la conversión de la medida cruda del ADC de la tensión
//             del bus de carga (v_bus) a un formato de punto fijo calibrado.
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
// @module    scaler_load_voltage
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
// @port      v_bus_raw 	- Entrada, 12-bit, Valor crudo del ADC para la tensión del bus (formato ufix12).
// @port      v_bus_scaled - Salida,  32-bit, Tensión del bus escalada en punto fijo (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module scaler_load_voltage (
    v_bus_raw,
    v_bus_scaled
);

  input [11:0] v_bus_raw;
  output signed [31:0] v_bus_scaled;

  wire [23:0] Gain1_mul_temp;
  wire signed [31:0] Gain1_out1;
  wire signed [31:0] Constant_out1;
  wire signed [31:0] Sum1_out1;

  // Recalibrado 2026-07-02 contra mediciones de referencia (ver "Measurement errors.txt"):
  // Ganancia = 8*2651/2^20 = 2.0226e-2 V/cuenta, Offset = 1935737/2^20 = +1.84606 V.
  assign Gain1_mul_temp = 12'b101001011011 * v_bus_raw;
  assign Gain1_out1 = {5'b0, {Gain1_mul_temp, 3'b000}};
  assign Constant_out1 = 32'sb00000000000111011000100101111001;
  assign Sum1_out1 = Gain1_out1 + Constant_out1;
  assign v_bus_scaled = Sum1_out1;

endmodule 

