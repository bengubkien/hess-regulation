//======================================================================
//
// @file       duty_cycle_calculator.v
// @brief      Calcula el ciclo de trabajo final sumando las componentes de
//             control de realimentación (feedback) y prealimentación (feedforward).
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo fue generado automáticamente a partir de un modelo
//             de MATLAB/Simulink. Es puramente combinacional.
//
//======================================================================


//======================================================================
// @module    duty_cycle_calculator
// @brief     Calcula el ciclo de trabajo final para el módulo PWM.
//
// @details
// Este módulo realiza la suma de las acciones de control de realimentación
// (feedback, proveniente del controlador PI) y prealimentación (feedforward).
// La ecuación que implementa es:
//
//   D_final = D_feedback + D_feedforward
//
// Dado que las entradas tienen diferentes formatos de punto fijo, el módulo
// primero las convierte a un formato común antes de sumarlas. Posteriormente,
// el resultado se escala y se satura a un valor máximo seguro para proteger
// el hardware de la etapa de potencia (evitando ciclos de trabajo del 100%).
//
// Es un módulo puramente combinacional, por lo que la salida `duty_cycle_final` se actualiza
// instantáneamente con cualquier cambio en las entradas.
//
// @port      duty_cycle_ff 	 - Entrada, 12-bit, Componente de prealimentación del ciclo de trabajo (formato ufix12_En12).
// @port      duty_cycle_fb    - Entrada, 21-bit, Componente de realimentación (salida del PI) del ciclo de trabajo (formato sfix21_En20).
// @port      duty_cycle_final - Salida,  12-bit, Ciclo de trabajo final (0-4095) para el módulo PWM (formato ufix12).
//======================================================================

`timescale 1 ns / 1 ns

module duty_cycle_calculator (
    duty_cycle_ff,
    duty_cycle_fb,
    duty_cycle_final
);

  input [11:0] duty_cycle_ff;  // ufix12_En12
  input signed [20:0] duty_cycle_fb;  // sfix21_En20
  output [11:0] duty_cycle_final;  // ufix12

  // Señales internas
  wire signed [31:0] Sum8_add_cast;  // sfix32_En20
  wire signed [31:0] Sum8_add_cast_1;  // sfix32_En20
  wire signed [31:0] Sum8_out1;  // sfix32_En20
  wire signed [63:0] Gain_out1;  // sfix64_En39
  wire [11:0] dtc_out;  // ufix12
  wire [11:0] Saturation2_out1;  // ufix12

  //------------------------------------------------------------------
  // Lógica de construcción del ciclo de trabajo
  //------------------------------------------------------------------

  // 1. Alinear los formatos de punto fijo para la suma.
  // Convierte la entrada de feedforward (ufix12_En12) a sfix32_En20.
  assign Sum8_add_cast = {12'b0, {duty_cycle_ff, 8'b00000000}};
  // Realiza una extensión de signo en la entrada de feedback para alinearla a 32 bits.
  assign Sum8_add_cast_1 = {{11{duty_cycle_fb[20]}}, duty_cycle_fb};

  // 2. Suma las dos componentes de control.
  assign Sum8_out1 = Sum8_add_cast + Sum8_add_cast_1;


  // 3. Escalar el resultado para el rango del PWM.
  assign Gain_out1 = 32'sb01111111111110000000000000000000 * Sum8_out1;


  // 4. Convertir a 12 bits y aplicar saturación básica (0% a 100%).
  // Si el resultado es positivo y desborda, satura a 4095. Si es negativo, satura a 0.
  // Si no, extrae los 12 bits correspondientes al ciclo de trabajo.
  assign dtc_out = ((Gain_out1[63] == 1'b0) && (Gain_out1[62:51] != 12'b000000000000) ? 12'b111111111111 :
              (Gain_out1[63] == 1'b1 ? 12'b000000000000 :
              Gain_out1[50:39]));


  // 5. Aplicar una segunda saturación a un límite máximo práctico.
  // Limita el ciclo de trabajo a 12'hE66 (3686, ~90% de 4095) para proteger el hardware.
  assign Saturation2_out1 = (dtc_out > 12'b111001100110 ? 12'b111001100110 : dtc_out);


  // 6. Asignar el valor final y saturado a la salida.
  assign duty_cycle_final = Saturation2_out1;

endmodule

