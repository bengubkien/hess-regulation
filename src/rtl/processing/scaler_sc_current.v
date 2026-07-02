//======================================================================
//
// @file       scaler_sc_current.v
// @brief      Realiza la conversión de la medida cruda del ADC de la corriente
//             del supercapacitor (SC) a un formato de punto fijo calibrado.
//
// @author     
// @date       2024-03-11
//
// @note       Este módulo fue generado automáticamente a partir de un modelo
//             de MATLAB/Simulink.
//
//======================================================================


//======================================================================
// @module    scaler_sc_current
// @brief     Escala la corriente del supercapacitor (SC) a un formato de punto fijo.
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
// @port      i_sc_raw	 - Entrada, 12-bit, Valor crudo del ADC para la corriente del SC (formato ufix12).
// @port      i_sc_scaled - Salida,  32-bit, Corriente del SC escalada en punto fijo (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module scaler_sc_current (
    i_sc_raw,
    i_sc_scaled
);

    input      [11:0] i_sc_raw;
    output signed [31:0] i_sc_scaled;

    wire signed [12:0] Gain1_cast;      // Entrada convertida a formato con signo.
    wire signed [44:0] Gain1_mul_temp;  // Resultado intermedio de la multiplicación (sfix45_En16).
    wire signed [43:0] Gain1_cast_1;    // Resultado truncado.
    wire signed [31:0] Gain1_out1;      // Resultado escalado y alineado a 32 bits.
    wire signed [31:0] Constant_out1;   // Constante de offset.
    wire signed [31:0] Sum1_out1;       // Resultado final de la suma.

    assign Gain1_cast = {1'b0, i_sc_raw};
    // Recalibrado 2026-07-02 contra mediciones de referencia (ver "Measurement errors.txt"):
    // Ganancia = 16*(-537)/2^20 = -8.1940e-3 A/cuenta, Offset = 18161527/2^20 = +17.32018 A.
    assign Gain1_mul_temp = 32'sb11111111111111111111110111100111 * Gain1_cast;
    assign Gain1_cast_1 = Gain1_mul_temp[43:0];
    assign Gain1_out1 = {Gain1_cast_1[27:0], 4'b0000};
    assign Constant_out1 = 32'sb00000001000101010001111101110111;
    assign Sum1_out1 = Gain1_out1 + Constant_out1;
    assign i_sc_scaled = Sum1_out1;

endmodule