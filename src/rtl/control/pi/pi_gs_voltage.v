//======================================================================
//
// @file       pi_gs_voltage.v
// @brief      Implementa un controlador PI de tensión con Planificación de
//             Ganancias (Gain Scheduling) para mejorar la respuesta dinámica.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo utiliza aritmética de punto fijo y múltiples
//             etapas de saturación para una implementación robusta.
//
//======================================================================


//======================================================================
// @module    pi_gs_voltage
// @brief     Controlador PI de tensión con Planificación de Ganancias (Gain Scheduling).
//
// @details
// Este módulo aplica el mismo principio de funcionamiento que un PI de tensión
// estándar, pero con una mejora clave: la Planificación de Ganancias (GS).
// Las ganancias del controlador (`Kp` y `Ki`) no son fijas, sino que se ajustan
// dinámicamente en función del punto de operación del sistema, que en este caso
// se mide a través de la corriente del inductor.
//
// La salida del PI es la corriente de referencia para el lazo de control interno,
// y el error se construye a partir de la tensión de bus y su referencia.
//
// El módulo puede operar en dos modos, seleccionados por `gain_scheduling_en`:
// 1.  GS Habilitado (`gain_scheduling_en` = 1): Las ganancias `Kp` y `Ki` son calculadas
//     por los submódulos `u_Kp` y `u_Ki` en función de la corriente del inductor.
// 2.  GS Deshabilitado (`gain_scheduling_en` = 0): Se utilizan ganancias fijas (`Kp_fixed`,
//     `Ki_fixed`), sintonizadas para un punto de operación específico (ej. "zona 1").
//
// La implementación utiliza aritmética de punto fijo y una estructura PI paralela
// con lógica de saturación (anti-windup) para el integrador y la salida final.
//
// @port      clk   	  	  		    - Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      reset_n  			 	 - Entrada, 1-bit,  Reset síncrono activo en bajo. Pone a cero el integrador.
// @port      gain_scheduling_en  - Entrada, 1-bit,  Habilita la Planificación de Ganancias (1: habilitado, 0: ganancias fijas).
// @port      v_bus_ref 			 - Entrada, 32-bit, Valor de referencia de la tensión de bus (formato sfix32_En20).
// @port      v_bus    				 - Entrada, 32-bit, Valor medido de la tensión de bus (formato sfix32_En20).
// @port      i_sc   				 - Entrada, 32-bit, Corriente medida del inductor, usada para la Planificación de Ganancias (formato sfix32_En20).
// @port      control_action      - Salida,  32-bit, Salida del controlador PI, que actúa como referencia de corriente para el lazo interno (formato sfix32_En20).
//======================================================================

`timescale 1 ns / 1 ns

module pi_gs_voltage (
    input                clk,
    input                reset_n,
    input                gain_scheduling_en,
    input  signed [31:0] v_bus_ref,
    input  signed [31:0] v_bus,
    input  signed [31:0] i_sc,
    output signed [31:0] control_action
);

  //------------------------------------------------------------------
  // Parámetros de punto fijo (ver módulo pi_voltage para detalles)
  //------------------------------------------------------------------
  localparam NB_INPUT = 32;
  localparam NBF_INPUT = 20;
  localparam NB_OUTPUT = 32;
  localparam NBF_OUTPUT = 20;
  localparam NB_TS = 25;
  localparam NBF_TS = 24;

  localparam NB_ERROR = NB_INPUT + 1;
  localparam NBF_ERROR = NBF_INPUT;
  localparam NB_MUL = NB_ERROR + NB_TS;
  localparam NBF_MUL = NBF_ERROR + NBF_TS;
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
  wire signed [31:0] Kp_out;  // Ganancia Kp calculada por el módulo GS.
  wire signed [31:0] Ki_out;  // Ganancia Ki calculada por el módulo GS.
  wire signed [31:0] Kp_fixed;  // Ganancia Kp fija (para modo no-GS).
  wire signed [31:0] Ki_fixed;  // Ganancia Ki fija (para modo no-GS).
  wire signed [24:0] Ts;  // Período de muestreo (Ts).
  wire signed [64:0] kp_mul;  // Kp * error (antes de saturación).
  wire signed [57:0] kp_mul_sat;  // Kp * error (saturado).
  wire signed [64:0] ki_mul;  // Ki * error.
  wire signed [89:0] ki_ts_mul;  // Ki * Ts * error (antes de saturación).
  wire signed [57:0] ki_ts_mul_sat;  // Ki * Ts * error (saturado).
  wire signed [58:0] discrete_time_integrator;  // Salida del sumador del integrador.
  wire signed [57:0] discrete_time_integrator_sat;  // Salida del integrador con anti-windup.
  reg signed [57:0] discrete_time_integrator_reg;  // Registro del integrador (z^-1).
  wire signed [58:0] pi;  // Salida del PI antes de la saturación final.

  //------------------------------------------------------------------
  // Instanciación de los módulos de cálculo de ganancias (GS)
  //------------------------------------------------------------------

  proportional_gain PROPORTIONAL_GAIN_INST(
      .inductor_current(i_sc), .proportional_gain(Kp_out)
  ); integral_gain INTEGRAL_GAIN_INST(
      .inductor_current(i_sc), .integral_gain(Ki_out)
  );

  //------------------------------------------------------------------
  // Definición de ganancias fijas y período de muestreo
  //------------------------------------------------------------------
  assign Kp_fixed = 32'h175C29;  // Kp = 1.46 en sfix32_En20
  assign Ki_fixed = 32'h6300000;  // Ki = 99 en sfix32_En20
  assign Ts = 25'h0000043;  // Ts = 4e-6 en sfix25_En24 (67/2^24 = 3.9935e-6)

  //------------------------------------------------------------------
  // Lógica del controlador
  //------------------------------------------------------------------
  // 1. Calcular el error de control.

  assign error = v_bus_ref - v_bus;  //33,20

  // 2. Calcular el término proporcional, seleccionando la ganancia Kp según el modo.	
  assign kp_mul = (gain_scheduling_en) ? error * Kp_out : error * Kp_fixed;
  // Saturar y ajustar formato del término proporcional.
  assign kp_mul_sat = (~|kp_mul[65 - 1 -: 1]||&kp_mul[65 - 1 -: 1]) ? {kp_mul[(40-1) + 14 -:54],{4{1'b0}}} :
    (kp_mul[65-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};

  // 3. Calcular el término integral, seleccionando la ganancia Ki según el modo.
  assign ki_mul = (gain_scheduling_en) ? error * Ki_out : error * Ki_fixed;
  assign ki_ts_mul = Ts * ki_mul;
  // Saturar y ajustar formato del término integral.
  assign ki_ts_mul_sat = (~|ki_ts_mul[90 - 1 -: 12]||&ki_ts_mul[90 - 1 -: 12]) ? {ki_ts_mul[(64-1) + 14 -:58]} :
    (ki_ts_mul[90-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};

  // 4. Integrador con anti-windup.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul_sat;

  assign discrete_time_integrator_sat = ( discrete_time_integrator <= {{9{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}} || discrete_time_integrator >= {{9{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} ) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : // saturacion y truncamiento
      (discrete_time_integrator[NB_ADD-1]) ? {{8{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} : {{8{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}};

  // 5. Sumar término proporcional e integral.
  assign pi = kp_mul_sat + discrete_time_integrator_sat;

  // 6. Aplicar saturación final a la salida del PI.
  assign control_action = (reset_n == 1'b0) ? {{NB_OUTPUT{1'b0}}} : ( pi <= {{10{1'b0}},{1'b1},{5{1'b0}},{43{1'b0}}} || pi >= {{10{1'b1}},{1'b1},{5{1'b0}},{43{1'b0}}} ) ? pi[(NBF_ADD-1) +  NBI_OUTPUT -:NB_OUTPUT] :
    (pi[59 - 1]) ? {{8{1'b1}},{{5{1'b0}}},{19{1'b0}}} : {{7{1'b0}},{1'b1},{5{1'b0}},{19{1'b0}}};//! saturacion y truncamiento

  // 7. Registro del integrador (implementa el retardo z^-1).
  always @(posedge clk or negedge reset_n) begin : Discrete_Time_Integrator_reg_process
    if (reset_n == 1'b0) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule

