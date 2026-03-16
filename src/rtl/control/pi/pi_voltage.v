//======================================================================
//
// @file       pi_voltage.v
// @brief      Implementa un controlador Proporcional-Integral (PI) digital
//             para un lazo de control de tensión.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo utiliza aritmética de punto fijo y lógica de
//             saturación (anti-windup) para una implementación robusta.
//
//======================================================================

//======================================================================
// @module    pi_tension
// @brief     Controlador Proporcional-Integral (PI) para un lazo de tensión.
//
// @details
// Este módulo implementa un controlador PI digital en su forma paralela.
// Calcula una salida de control basada en el error entre una referencia
// y una señal medida. La ecuación en el dominio del tiempo discreto es:
//
//   salida[n] = Kp * error[n] + Ki * sum(error[k] * Ts)
//
// Donde:
// - `error[n]` = `v_sc_ref` - `v_sc`
// - La parte integral se implementa con un acumulador (`discrete_time_integrator_reg`).
// - `Kp` (ganancia proporcional) y `Ki*Ts` (ganancia integral discreta) son
//   constantes precalculadas.
//
// El diagrama de flujo del controlador es:
//
//      v_sc_ref --->(-)-----------(Kp)------------> control_action
//                    ^  |                      |     
//      v_sc ---------┘  └----(-Ki*Ts)--(+)-----|
//                                       ^      |
//                                       └-(z1)-┘
//
// Para prevenir el desbordamiento del integrador (efecto "wind-up"), se aplica
// una lógica de saturación a la salida del integrador y a la salida final.
// Todas las operaciones se realizan en aritmética de punto fijo, cuyos formatos
// se definen mediante los parámetros `NB_*` y `NBF_*`.
//
// @port      clk       		 - Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      reset     		 - Entrada, 1-bit,  Reset síncrono activo en alto. Pone a cero el integrador.
// @port      v_sc_ref  		 - Entrada, 32-bit, Valor de referencia de la tensión (formato sfix32_En20).
// @port      v_sc  			    - Entrada, 32-bit, Valor medido de la tensión (formato sfix32_En20).
// @port      control_action   - Salida,  32-bit, Salida del controlador PI (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module pi_voltage (
    input                clk,
    input                reset,
    input  signed [31:0] v_sc_ref,
    input  signed [31:0] v_sc,
    output signed [31:0] control_action
);

  //------------------------------------------------------------------
  // Parámetros de punto fijo
  //------------------------------------------------------------------
  // Definen la precisión de las señales y los coeficientes.
  localparam NB_INPUT = 32;  // Ancho de bits de las entradas.
  localparam NBF_INPUT = 20;  // Bits fraccionarios de las entradas/salidas.
  localparam NB_K = 25;  // Ancho de bits de las constantes de ganancia.
  localparam NBF_K = 24;  // Bits fraccionarios de las constantes de ganancia.
  localparam NB_OUTPUT = 32;  // Ancho de bits de la salida.
  localparam NBF_OUTPUT = 20;  // Bits fraccionarios de la salida.

  // Parámetros derivados para cálculos internos
  localparam NB_ERROR = NB_INPUT + 1;
  localparam NBF_ERROR = NBF_INPUT;
  localparam NB_MUL = NB_ERROR + NB_K;
  localparam NBF_MUL = NBF_ERROR + NBF_K;
  localparam NBI_MUL = NB_MUL - NBF_MUL;
  localparam NB_ADD = NB_MUL + 1;
  localparam NBF_ADD = NBF_MUL;
  localparam NBI_ADD = NB_ADD - NBF_ADD;
  localparam NB_SAT_INTEGRATOR = NBI_ADD - NBI_MUL;
  localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;
  localparam NB_SAT_OUTPUT = (NBI_ADD) - (NBI_OUTPUT);

  //------------------------------------------------------------------
  // Señales internas
  //------------------------------------------------------------------
  wire signed [NB_ERROR-1:0] error;  // Señal de error (ref - med).
  wire signed [NB_K-1:0] kp_i;  // Ganancia proporcional Kp.
  wire signed [NB_K-1:0] ki_ts;  // Ganancia integral discreta (Ki * Ts).
  wire signed [NB_MUL-1:0] kp_mul;  // Término proporcional (Kp * error).
  wire signed [NB_MUL-1:0] ki_ts_mul;  // Término a integrar (Ki * Ts * error).
  wire signed [NB_ADD-1:0] discrete_time_integrator;  // Salida del sumador del integrador.
  wire signed [NB_MUL-1:0] discrete_time_integrator_sat;  // Salida del integrador con anti-windup.
  reg signed [NB_MUL-1:0] discrete_time_integrator_reg;  // Registro del integrador (z^-1).
  wire signed [NB_ADD-1:0] D;  // Salida del PI antes de la saturación final.

  //------------------------------------------------------------------
  // Coeficientes del controlador
  //------------------------------------------------------------------
  // Ganancias precalculadas en formato de punto fijo sfix25_En24 (Q1.24).
  assign kp_i = 25'h0800000;  // Kp = 0.5
  assign ki_ts = 25'h0000004;  // Ki*Ts = 4 / 2^24 ≈ 2.38e-7 (valor original: 0.05 * 5e-6)

  //------------------------------------------------------------------
  // Lógica del controlador
  //------------------------------------------------------------------

  // 1. Calcular el error de control.

  assign error = v_sc_ref - v_sc;  //33,20

  // 2. Calcular el término proporcional.
  assign kp_mul = error * kp_i;  //33,20 * 25,24 = 58,44

  // 3. Calcular el término a ser integrado.
  assign ki_ts_mul = error * ki_ts;  //33,20 * 25,24 = 58,44

  // 4. Sumar el término actual al valor anterior del integrador.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul; //58,44 + 58,44 = 59,44


  // 5. Aplicar saturación (anti-windup) al integrador.
  // Limita el valor del integrador para evitar que crezca indefinidamente.
  assign discrete_time_integrator_sat = (~|discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]||&discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : // saturacion y truncamiento
      (discrete_time_integrator[NB_ADD-1]) ? 58'b11_1111_1111_1110_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000 : 58'b00_0000_0000_0010_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000;

  // 6. Sumar el término proporcional y el término integral (saturado)
  assign D = kp_mul + discrete_time_integrator_sat;

  // 7. Aplicar saturación final a la salida del PI y ajustar al formato de salida.
  assign control_action = (reset == 1'b1) ? {NB_OUTPUT{1'b0}} : (~|D[NB_ADD - 1 -: NB_SAT_OUTPUT]||&D[NB_ADD - 1-: NB_SAT_OUTPUT]) ? D[(NBF_ADD-1) + NBI_OUTPUT -:NB_OUTPUT] :
    (D[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};//! saturacion y truncamiento


  // 8. Registro del integrador (implementa el retardo z^-1).
  always @(posedge clk or posedge reset) begin : Discrete_Time_Integrator_reg_process
    if (reset == 1'b1) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule
