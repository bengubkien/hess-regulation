//======================================================================
//
// @file       tb_pi_gs_voltage.v
// @brief      Testbench para el controlador PI de tensión con GS.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_pi_gs_voltage
// @brief     Verifica el control de tensión con programación de ganancias (GS).
//
// @details
// Valida el control de lazo externo de tensión del bus DC:
// 1. Seguimiento de referencia de tensión cerrando el lazo con el control de corriente.
// 2. Verificación del efecto de habilitar/deshabilitar Gain Scheduling (GS).
// 3. Respuesta dinámica ante cambios de consigna en diferentes puntos de operación.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_pi_gs_voltage ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;  // 4 us
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg                gain_scheduling_en;
  reg  signed [31:0] v_bus_ref;
  reg  signed [31:0] v_bus_meas;
  reg  signed [31:0] i_sc;           // Corriente del inductor (variable de planificación)
  wire signed [31:0] control_action; // Salida del PI de tensión (I_ref)
  wire signed [20:0] duty_cycle;     // Salida del PI de corriente

  //--------------------------------------------------------------------
  // Controlador de corriente interno
  //--------------------------------------------------------------------
  pi_current PI_INNER (
    .clk                (clk),
    .reset_n            (reset_n),
    .integral_action_en (1'b1),
    .current_ref        (control_action), // I_ref del lazo externo
    .current            (i_sc),
    .control_action     (duty_cycle)
  );

  //--------------------------------------------------------------------
  // Modelo de planta: Convertidor boost DC/DC real
  // L = 200uH, C = 2200uF, V_in = 12V, R_load = 24ohm
  //--------------------------------------------------------------------
  localparam signed [31:0] V_IN = 32'sd12582912;   // 12V en Q20 (12 * 1048576)
  localparam signed [31:0] TS_OVER_L = 32'sd20972; // (4us / 200uH) en Q20
  localparam signed [31:0] TS_OVER_C = 32'sd1907;  // (4us / 2200uF) en Q20
  localparam signed [31:0] TS_OVER_CR = 32'sd79;   // (4us / (2200uF * 24)) en Q20
  localparam signed [31:0] ONE_Q20 = 32'sd1048576; // 1.0 en Q20

  reg signed [31:0] d_sat;
  reg signed [31:0] one_minus_d;
  
  reg signed [63:0] term_vout_d;
  reg signed [63:0] term_i_delta;
  reg signed [63:0] term_i_d;
  reg signed [63:0] term_v_delta;
  reg signed [63:0] term_v_leak;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc <= 32'sd0;
      v_bus_meas <= V_IN; // Los capacitores suelen empezar pre-cargados a V_in
    end else begin
      // Saturar el ciclo de trabajo a [0, 0.95]
      if (duty_cycle < 0) d_sat = 0;
      else if (duty_cycle > 32'sd996147) d_sat = 32'sd996147; // 0.95 en Q20
      else d_sat = duty_cycle;
      
      one_minus_d = ONE_Q20 - d_sat;
      
      // Ecuación de corriente del inductor: i_L(k+1) = i_L(k) + (V_in - (1-D)*V_out) * (Ts/L)
      term_vout_d = (one_minus_d * v_bus_meas) >>> 20;
      term_i_delta = ((V_IN - term_vout_d) * TS_OVER_L) >>> 20;
      i_sc <= i_sc + term_i_delta[31:0];
      
      // Ecuación de tensión del salida: v_out(k+1) = v_out(k) + ((1-D)*i_L * Ts/C) - (v_out * Ts/CR)
      term_i_d = (one_minus_d * i_sc) >>> 20;
      term_v_delta = (term_i_d * TS_OVER_C) >>> 20;
      term_v_leak = (v_bus_meas * TS_OVER_CR) >>> 20;
      v_bus_meas <= v_bus_meas + term_v_delta[31:0] - term_v_leak[31:0];
    end
  end

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check;
    input [255:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[APROBADO] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FALLIDO] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  pi_gs_voltage DUT (
    .clk                (clk),
    .reset_n            (reset_n),
    .gain_scheduling_en (gain_scheduling_en),
    .v_bus_ref          (v_bus_ref),
    .v_bus              (v_bus_meas),
    .i_sc               (i_sc),
    .control_action     (control_action)
  );

  //--------------------------------------------------------------------
  // Generación del reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Registro de datos para graficado externo
  //--------------------------------------------------------------------
  integer log_file;
  initial begin
    log_file = $fopen("scripts/matlab/data/tb_pi_gs_voltage_data.txt", "w");
    $fdisplay(log_file, "time,v_ref,v_meas,i_ref");
  end

  always @(posedge clk) begin
    if (reset_n) begin
      $fdisplay(log_file, "%t,%d,%d,%d", $time, v_bus_ref, v_bus_meas, control_action);
    end
  end

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Fase 2.3: Controlador PI-GS de tensiòn");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Reset — salida e integrador = 0
    //------------------------------------------------------------------
    reset_n = 1'b0;
    gain_scheduling_en = 1'b1;
    v_bus_ref = 30 * Q20; // Referencia de 30V
    repeat (5) @(posedge clk);
    check("Reset: control_action = 0", control_action == 32'sd0);
    check("Reset: i_sc = 0", i_sc == 32'sd0);

    //------------------------------------------------------------------
    // Prueba 2: Respuesta al escalón — seguimiento de referencia
    //------------------------------------------------------------------
    reset_n = 1'b1;
    v_bus_ref = 30 * Q20; // Referencia de 30V
    $display("  Aplicando escalón: V_ref = 30V...");
    repeat (4000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  Después de 4000 ciclos: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Respuesta al escalón: verificación temprana", error < (10 * Q20));

    //------------------------------------------------------------------
    // Prueba 3: Continuar — debería converger más
    //------------------------------------------------------------------
    repeat (160000) @(posedge clk); 
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  Después de 164000 ciclos totales: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Estado estacionario: error < 7%% del ref", error < (30 * Q20 / 14));

    //------------------------------------------------------------------
    // Prueba 4: Cambio de referencia — seguimiento de nueva referencia
    //------------------------------------------------------------------
    v_bus_ref = 20 * Q20;  // Salto a 20V
    $display("  Aplicando nuevo escalón: V_ref = 20V...");
    repeat (100000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  Después de 100000 ciclos para nuevo escalón: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Seguimiento de cambio de referencia: error < 5%%", error < (20 * Q20 / 20));

    //------------------------------------------------------------------
    // Prueba 5: Reset en medio de operación — limpia el integrador
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset en medio de operación: control_action = 0", control_action == 32'sd0);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Prueba 6: Deshabilitar gain scheduling — modo de ganancias fijas
    //------------------------------------------------------------------
    gain_scheduling_en = 1'b0;
    v_bus_ref = 30 * Q20;
    repeat (100000) @(posedge clk);
    error = v_bus_ref - v_bus_meas;
    if (error < 0) error = -error;
    $display("  Modo de ganancias fijas: V_meas=%0d, error=%0d", v_bus_meas, error);
    check("Modo de ganancias fijas: moviéndose hacia la referencia", v_bus_meas > 20 * Q20);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Controlador PI-GS de tensión: %0d/%0d APROBADO", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODAS LAS PRUEBAS APROBADAS");
    $display("========================================");
    $fclose(log_file);
    $stop;
  end

endmodule
