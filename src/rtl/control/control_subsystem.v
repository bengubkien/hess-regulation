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
// @port      control_config    - Entrada, Bus de 16 bits con la configuración del control. Ya no viene de los
//                                switches: lo escribe la interfaz gráfica por UART (registro 0x00 del
//                                decodificador). Los switches de la placa quedaron sólo para habilitar
//                                las salidas PWM.
//                                 control_config[0]: Selección de controlador (PI/STC).
//                                 control_config[1]: Cascada del convertidor 1 (PI de tensión del bus).
//                                                    En 0 el lazo de corriente toma la referencia externa.
//                                 control_config[2]: Cascada del convertidor 2 (PI de tensión de los SC).
//                                                    En 0 el lazo de corriente toma la referencia externa.
//                                 control_config[3]: Habilitación de feedforward.
//                                 control_config[5:4]: Ley adaptiva por convertidor. Reservados: adaptive_law
//                                                    está en el proyecto pero todavía no se instancia, así
//                                                    que hoy no los lee nadie.
//                                 control_config[6]: Sin uso.
//                                 control_config[7]: Habilitación de gain-scheduling.
//                                 control_config[15:8]: Libres. El bus se llevó a 16 bits antes de necesitar
//                                                    el primero de ellos: cambiar el ancho del registro con
//                                                    bitstreams ya en uso obliga a que la interfaz distinga
//                                                    dos formatos, y esto lo evita de una vez.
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
    input        clk,
    input        reset_n,
    input [15:0] control_config,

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
  // USE_STC = 1 elabora la rama super-twisting y la deja alcanzable desde la
  // interfaz con control_config[0]. El parámetro sigue existiendo porque es el
  // interruptor que saca la rama entera del diseño si hace falta volver a un
  // bitstream sólo-PI: con 0, las expresiones `& ~stc_en` de los PI se
  // simplifican solas y ningún módulo del STC ocupa lógica.
  //
  // Quien cambie este parámetro tiene que cambiar dos cosas más:
  //   - tb_control_subsystem.RUN_STC_SIM, que decide si el banco corre la
  //     segunda simulación o la saltea.
  //   - La interfaz gráfica, que ya no le pregunta a la placa qué contiene:
  //     ofrece el selector de arquitectura siempre. Con USE_STC = 0 el bit
  //     llega a lógica que no se elaboró y la placa lo acusa igual, así que
  //     un bitstream sólo-PI hay que saberlo, no se detecta.
  //
  // Dos cosas que valían cuando la rama estaba desconectada siguen valiendo, y
  // no las arregla este parámetro:
  //   1. Las superficies s_bat/s_sc toman las referencias externas directamente
  //      y no pasan por el mux de cascada, de modo que control_config[1] y
  //      control_config[2] no significan nada en modo STC. La interfaz ya no
  //      los manda cuando el selector está en STC.
  //   2. El pasaje entre PI y STC no es sin salto: resetea el integrador de uno
  //      y libera el otro con estado cero, sin dejar de conmutar. Hoy lo único
  //      que lo contiene es el operador y los switches de PWM; el enclavamiento
  //      que lo impide con la potencia energizada es trabajo aparte.
  localparam USE_STC = 1;

  wire stc_en;

  assign stc_en = (USE_STC != 0) ? control_config[0] : 1'b0;

  //----------- Lógica Interna del Subsistema -----------

  // Selección de la referencia para los lazos de corriente. Cada bit elige
  // entre cascada (la referencia la genera el PI de tensión) y corriente
  // directa (la referencia la fija el operador desde la interfaz).
  assign Isc_ref_input_pi  = (control_config[1]) ? I_sc_ref_pi : i_sc_ref;
  assign Ibat_ref_input_pi = (control_config[2]) ? I_bat_ref_pi : i_bat_ref;

  assign isc_ref_display  = Isc_ref_input_pi;
  assign ibat_ref_display = Ibat_ref_input_pi;

  //====================================================================
  // --- ARQUITECTURA CON CONTROLADORES PROPORCIONALES-INTEGRALES ---
  //====================================================================

  // Lazo de control de tensión del bus (genera referencia de corriente para convertidor 1)
  pi_gs_voltage PI_V_BUS_INST (
      .clk               (clk),
      .reset_n           (control_config[1] & ~stc_en),  // Reset si STC está activo
      .gain_scheduling_en(control_config[7]),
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
      .reset_n       (control_config[2] & ~stc_en),
      .v_sc_ref      (v_sc_ref),
      .v_sc          (v_sc),
      .control_action(I_bat_ref_pi)
  );

  // Lazo de control de corriente del convertidor 2
  pi_current PI_I_BAT_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en),
      // Simétrica con PI_I_SC. El interruptor que la apagaba colgaba de SW[8],
      // el mismo que habilitaba las comunicaciones, y venía así desde el
      // primer commit del archivo sin ninguna razón de control detrás: los dos
      // lazos son el mismo módulo haciendo el mismo trabajo. Sin acción
      // integral queda error de régimen permanente, que es un experimento de
      // puesta en marcha, no un modo de operación.
      .integral_action_en(1'b1),
      .current_ref(Ibat_ref_input_pi),
      .current(i_bat),
      .control_action(w_D_feedback2_pi)
  );

  //====================================================================
  // --- ARQUITECTURA DE CONTROLADORES SUPER-TWISTING ---
  //====================================================================
  //
  // Elaborada con USE_STC = 1 (ver el comentario del parámetro más arriba).
  // Queda dentro de un generate, y no descomentada, para que sacarla del
  // diseño vuelva a ser un solo cambio.
  //
  // Las ganancias son constantes acá. Los registros 0x20-0x2F del decodificador
  // están reservados para hacerlas escribibles desde la interfaz, que es lo que
  // hace falta para sintonizar sin recompilar, pero todavía no se cablearon.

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
      .enable        (control_config[3]),
      .control_action(w_D_feedforward1)
  );
  feedforward_voltage FF_V_BUS_INST (
      .v_sc          (v_bat),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_config[3]),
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
