//======================================================================
//
// @file       pi_current.v
// @brief      Implementa un controlador Proporcional-Integral (PI) digital
//             para un lazo de control de corriente.
//
// @author  
// @date       2024-05-21
////
// @note       Este módulo utiliza aritmética de punto fijo y lógica de
//             saturación (anti-windup). La acción integral puede ser
//             deshabilitada.
//
//======================================================================


//======================================================================
// @module    pi_corriente
// @brief     Controlador Proporcional-Integral (PI) para un lazo de corriente.
//
// @details
// Este módulo implementa un controlador PI digital que forma el lazo de control
// interno en una arquitectura de control en cascada. Su objetivo es forzar
// que la corriente medida (`current`) siga a la referencia de corriente
// (`current_ref`), que típicamente es generada por un lazo de control
// de tensión externo.
//
// La salida del controlador, `control_action`, es la componente de realimentación
// del ciclo de trabajo que se sumará a la componente de prealimentación para
// formar el ciclo de trabajo final del PWM.
//
// La ecuación en el dominio del tiempo discreto es:
//   salida[n] = Kp * error[n] + Ki * sum(error[k] * Ts)
//
// El módulo incluye una entrada `integral_action_en` que permite deshabilitar la acción
// integral (haciendo Ki*Ts = 0), lo que puede ser útil para ciertas condiciones
// de operación o para prevenir el windup de forma externa. También incluye
// lógica de saturación interna para el integrador y la salida.
//
// @port      clk              		- Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      reset_n          		- Entrada, 1-bit,  Reset síncrono activo en bajo. Pone a cero el integrador.
// @port      integral_action_en    - Entrada, 1-bit,  Habilita la acción integral (1: Habilitado, 0: Deshabilitado).
// @port      current_ref 			 	- Entrada, 32-bit, Valor de referencia de la corriente (formato sfix32_En20).
// @port      current      			- Entrada, 32-bit, Valor medido de la corriente (formato sfix32_En20).
// @port      control_action     	- Salida,  21-bit, Componente de feedback del ciclo de trabajo (formato sfix21_En20).
//======================================================================

`timescale 1 ns / 1 ns

module pi_current (
    input                clk,
    input                reset_n,
    input                integral_action_en,
    input  signed [31:0] current_ref,
    input  signed [31:0] current,
    output signed [20:0] control_action
);

  //------------------------------------------------------------------
  // Parámetros de punto fijo (ver módulo pi_voltage para detalles)
  //------------------------------------------------------------------
  localparam NB_INPUT = 32;
  localparam NBF_INPUT = 20;
  localparam NB_OUTPUT = 21;
  localparam NBF_OUTPUT = 20;
  localparam NB_K = 25;
  localparam NBF_K = 24;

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
  // Coeficientes del Controlador PI
  //------------------------------------------------------------------ 
  // Ganancias precalculadas en formato de punto fijo sfix25_En24 (Q1.24).
  assign kp_i = 25'h00DD2F1;  // Kp = 0.027
  assign ki_ts = (integral_action_en) ? 25'h000183F : 25'b0; // Ki*Ts = 6207 / 2^24 (si está habilitado)

  assign kp_i_r = kp_i;
  assign ki_ts_r = ki_ts;

  //------------------------------------------------------------------
  // Lógica del controlador
  //------------------------------------------------------------------

  // 1. Calcular el error de control. 
  assign error = current_ref - current;

  // 2. Calcular el término proporcional.
  assign kp_mul = error * kp_i;

  // 3. Calcular el término a ser integrado.
  assign ki_ts_mul = error * ki_ts;

  // 4. Integrador con anti-windup.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul; //58,44 + 58,44 = 59,44

  assign discrete_time_integrator_sat = (~|discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]||&discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] :
      (discrete_time_integrator[NB_ADD-1]) ? 58'b11_1111_1111_1110_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000 : 58'b00_0000_0000_0010_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000; // Lógica de saturación original

  // 5. Sumar término proporcional e integral.
  assign D = kp_mul + discrete_time_integrator_sat;

  // 6. Aplicar saturación final a la salida y ajustar al formato de salida.
  assign control_action = (~reset_n) ? {NB_OUTPUT{1'b0}} : (~|D[NB_ADD - 1 -: NB_SAT_OUTPUT]||&D[NB_ADD - 1-: NB_SAT_OUTPUT]) ? D[(NBF_ADD-1) + 2 -:NB_OUTPUT] :
    (D[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};//! saturacion y truncamiento

  // 7. Registro del integrador (implementa el retardo z^-1).
  always @(posedge clk or negedge reset_n) begin : Discrete_Time_Integrator_reg_process
    if (~reset_n) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule
