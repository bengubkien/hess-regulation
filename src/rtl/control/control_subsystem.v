//======================================================================
//
// @file       control_subsystem.v
// @brief      Subsistema de control que implementa los lazos de control en
//             cascada para los dos convertidores de potencia.
//
// @author     bengubkien
// @date       2025-06-27
//
//======================================================================


//======================================================================
// @module    control_subsystem
// @brief     Implementa el algoritmo de control para los convertidores.
//
// @details
// Este módulo es el núcleo del sistema de control. Recibe las señales
// medidas (ya filtradas) y las referencias de control, y calcula los ciclos
// de trabajo finales para los dos módulos PWM.
//
// TODO: Reescribir esto una vez modularizados los controladores.
//
// La arquitectura de control para cada convertidor es la siguiente:
// 1.  Lazo de control externo (tensión): Un controlador PI (con o sin
//     Gain Scheduling) calcula el error de tensión y genera una referencia
//     de corriente para el lazo interno.
// 2.  Lazo de control interno (corriente): Un controlador PI de corriente
//     fuerza a que la corriente del inductor siga la referencia generada por
//     el lazo de tensión. Su salida es la componente de feedback del ciclo
//     de trabajo.
// 3.  Prealimentación (feedforward): En paralelo, un bloque calcula la
//     componente de feedforward del ciclo de trabajo basándose en las tensiones
//     de entrada y salida, para mejorar la respuesta a transitorios.
// 4.  Cálculo del ciclo de trabajo: Finalmente, las componentes de feedback
//     y feedforward se suman para obtener el ciclo de trabajo definitivo.
//
// El módulo utiliza señales de los switches de la placa para habilitar o
// deshabilitar diferentes partes del control (ej. acción integral, feedforward, etc.).
//
// @port      clk          	  - Entrada, Reloj para la lógica síncrona del control.
// @port      reset_n    		  - Entrada, Reset principal del sistema.
// @port      control_switches  - Entrada, Bus de 8 bits con las señales de los switches para configurar el control.
//                                 control_switches[0] (SW[2]): Selección de controlador (PI/STC);
//                                                              sin uso mientras USE_STC = 0.
//                                 control_switches[1] (SW[3]): Habilitación del PI de tensión del bus.
//                                 control_switches[2] (SW[4]): Habilitación de la regulación de tensión de SC.
//                                 control_switches[3] (SW[5]): Habilitación de feedforward.
//                                 control_switches[6] (SW[8]): Habilitación de acción integral en PI_I_BAT.
//                                 control_switches[7] (SW[9]): Habilitación de gain-scheduling.
//
// @portgroup Entradas de Señales Medidas
// @port      i_sc, i_bat, v_sc, v_bat, v_bus - Entradas de 32 bits con las señales filtradas.
//
// @portgroup Entradas de Referencias
// @port      i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref - Entradas de 32 bits con las referencias de control.
//
// @portgroup Salidas de Ciclo de Trabajo
// @port      d_1, d_2 - Salidas de 12 bits con los ciclos de trabajo finales para los PWMs.
//
// @portgroup Salidas de Visualización
// @port      isc_ref_display, ibat_ref_display - Salidas de 32 bits con la referencia de corriente
//            efectivamente utilizada por cada lazo interno (mux entre referencia externa y la
//            generada por el lazo de tensión), para mostrar en el display.
//======================================================================

`timescale 1ns / 1ps

module control_subsystem (
    // --- Entradas de Control y Reloj ---
    input       clk,
    input       reset_n,
    input [7:0] control_switches, // SW[9:2]

    // --- Entradas de Señales Medidas ---
    input signed [31:0] i_sc,
    input signed [31:0] i_bat,
    input signed [31:0] v_sc,
    input signed [31:0] v_bat,
    input signed [31:0] v_bus,

    // --- Entradas de Referencias ---
    input signed [31:0] i_sc_ref,
    input signed [31:0] i_bat_ref,
    input signed [31:0] v_sc_ref,
    input signed [31:0] v_bus_ref,

    // --- Salidas ---
    output [11:0] d_1,
    output [11:0] d_2,

    // --- Salidas para visualización ---
    output signed [31:0] isc_ref_display,
    output signed [31:0] ibat_ref_display
);

  //----------- Wires Internos para interconectar los módulos -----------
  wire signed [31:0] I_sc_ref_pi;
  wire signed [31:0] Isc_ref_input_pi;
  wire signed [31:0] I_bat_ref_pi;
  wire signed [31:0] Ibat_ref_input_pi;
  wire signed [20:0] w_D_feedback1_pi;
  wire signed [20:0] w_D_feedback2_pi;
  wire signed [20:0] w_D_feedback1;
  wire signed [20:0] w_D_feedback2;
  wire signed [11:0] w_D_feedforward1;
  wire signed [11:0] w_D_feedforward2;

  //----------- Selección de arquitectura de control -----------
  //
  // USE_STC = 0 deja fuera del diseño toda la rama super-twisting: sus módulos
  // siguen en el proyecto y se siguen compilando y verificando por separado
  // (tb_stc, tb_s_bat, tb_s_sc), pero no se instancian aquí. Volver a
  // conectarla es poner este parámetro en 1.
  //
  // Motivo de la desconexión, mientras se termina de pulir la interfaz del PI:
  //   1. SW[2] servía a la vez de selector del display y de selector de
  //      controlador, así que mirar el convertidor 2 en el display cambiaba la
  //      ley de control con la etapa de potencia en marcha.
  //   2. Las superficies s_bat/s_sc toman las referencias externas directamente
  //      y no pasan por el mux de cascada, de modo que control_switches[1] y
  //      control_switches[2] no significan nada en modo STC.
  //   3. El pasaje entre PI y STC no es sin salto: resetea el integrador de uno
  //      y libera el otro con estado cero, sin dejar de conmutar.
  //
  // Nota para cuando se reconecte: no usar control_switches[4]/[5] (SW[6]/SW[7])
  // como selector, ya que esos bits controlan la habilitación física de las
  // salidas PWM en pwm_subsystem y acoplarían ambas funciones.
  localparam USE_STC = 0;

  wire stc_en;

  // Con USE_STC = 0 esto es una constante: las expresiones `& ~stc_en` de los PI
  // se simplifican solas y control_switches[0] queda sin conectar.
  assign stc_en = (USE_STC != 0) ? control_switches[0] : 1'b0;

  //----------- Lógica Interna del Subsistema -----------

  // Selección de la referencia para los lazos de corriente
  // SW[3] -> control_switches[1]
  // SW[4] -> control_switches[2]
  assign Isc_ref_input_pi  = (control_switches[1]) ? I_sc_ref_pi : i_sc_ref;
  assign Ibat_ref_input_pi = (control_switches[2]) ? I_bat_ref_pi : i_bat_ref;

  assign isc_ref_display  = Isc_ref_input_pi;
  assign ibat_ref_display = Ibat_ref_input_pi;

  //====================================================================
  // --- ARQUITECTURA CON CONTROLADORES PROPORCIONALES-INTEGRALES ---
  //====================================================================

  // Lazo de control de tensión del bus (genera referencia de corriente para convertidor 1)
  pi_gs_voltage PI_V_BUS_INST (
      .clk               (clk),
      .reset_n           (control_switches[1] & ~stc_en),  // Reset si STC está activo
      .gain_scheduling_en(control_switches[7]),  // SW[9]
      .v_bus_ref         (v_bus_ref),
      .v_bus             (v_bus),
      .i_sc              (i_sc),
      .control_action    (I_sc_ref_pi)
  );

  // Lazo de control de corriente del convertidor 1
  pi_current PI_I_SC_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en),
      .integral_action_en(1'b1),
      .current_ref(Isc_ref_input_pi),
      .current(i_sc),
      .control_action(w_D_feedback1_pi)
  );

  // Lazo de control de tensión de supercapacitores (genera referencia de corriente para convertidor 2)
  pi_voltage PI_V_SC_INST (
      .clk           (clk),
      .reset_n       (control_switches[2] & ~stc_en),
      .v_sc_ref      (v_sc_ref),
      .v_sc          (v_sc),
      .control_action(I_bat_ref_pi)
  );

  // Lazo de control de corriente del convertidor 2
  pi_current PI_I_BAT_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en),
      .integral_action_en(control_switches[6]),  // SW[8]
      .current_ref(Ibat_ref_input_pi),
      .current(i_bat),
      .control_action(w_D_feedback2_pi)
  );

  //====================================================================
  // --- ARQUITECTURA DE CONTROLADORES SUPER-TWISTING ---
  //====================================================================
  //
  // Desconectada mientras USE_STC = 0 (ver el comentario del parámetro más
  // arriba). Queda dentro de un generate en vez de comentada para que siga
  // compilando y para que reconectarla sea un solo cambio.

  generate
    if (USE_STC != 0) begin : g_stc

      wire signed [31:0] w_s1;
      wire signed [31:0] w_s2;
      wire signed [20:0] w_D_feedback1_stc;
      wire signed [20:0] w_D_feedback2_stc;
      wire               stc_reset;

      // Reset del STC si el sistema está en reset o el STC está deshabilitado.
      assign stc_reset = ~reset_n | ~stc_en;

      // Cálculo de las superficies de deslizamiento
      s_bat SURFACE_BAT_INST (
          .i_bat(i_bat),
          .i_bat_ref(i_bat_ref),
          .v_sc_ref(v_sc_ref),
          .v_sc(v_sc),
          .s_bat(w_s1)
      );

      s_sc SURFACE_SC_INST (
          .v_bus(v_bus),
          .v_bus_ref(v_bus_ref),
          .i_sc_ref(i_sc_ref),
          .i_sc(i_sc),
          .s_sc(w_s2)
      );

      // Controladores Super-Twisting para ambos convertidores
      stc STC_SC_INST (
          .clk(clk),
          .reset(stc_reset),
          .clk_enable(1'b1),
          .s(w_s2),
          .alpha(32'h5DC000),  // alpha_sc = 1500.0 (En12)
          .lambda(32'h3C000),  // lambda_sc = 60.0 (En12)
          .ce_out(),
          .u(w_D_feedback1_stc)
      );

      stc STC_BAT_INST (
          .clk(clk),
          .reset(stc_reset),
          .clk_enable(1'b1),
          .s(w_s1),
          .alpha(32'h3E8000),  // alpha_bat = 1000.0 (En12)
          .lambda(32'h32000),  // lambda_bat = 50.0 (En12)
          .ce_out(),
          .u(w_D_feedback2_stc)
      );

      // Multiplexor de selección de controlador
      assign w_D_feedback1 = (stc_en) ? w_D_feedback1_stc : w_D_feedback1_pi;
      assign w_D_feedback2 = (stc_en) ? w_D_feedback2_stc : w_D_feedback2_pi;

    end else begin : g_pi_only

      // Sin rama STC: el ciclo de trabajo viene siempre de los PI de corriente.
      assign w_D_feedback1 = w_D_feedback1_pi;
      assign w_D_feedback2 = w_D_feedback2_pi;

    end
  endgenerate

  //====================================================================
  // --- ENSAMBLAJE FINAL DE SALIDA ---
  //====================================================================

  // Prealimentación (feed-forward) para ambos convertidores
  feedforward_voltage FF_V_SC_INST (
      .v_sc          (v_sc),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_switches[3]),  // SW[5]
      .control_action(w_D_feedforward1)
  );
  feedforward_voltage FF_V_BUS_INST (
      .v_sc          (v_bat),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_switches[3]),  // SW[5]
      .control_action(w_D_feedforward2)
  );

  // Sumador para construir el ciclo de trabajo final
  duty_cycle_calculator D_1_INST (
      .duty_cycle_ff(w_D_feedforward1),
      .duty_cycle_fb(w_D_feedback1),
      .duty_cycle_final(d_1)
  );
  duty_cycle_calculator D_2_INST (
      .duty_cycle_ff(w_D_feedforward2),
      .duty_cycle_fb(w_D_feedback2),
      .duty_cycle_final(d_2)
  );

endmodule
