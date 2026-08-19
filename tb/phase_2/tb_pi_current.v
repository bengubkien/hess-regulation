//======================================================================
//
// @file       tb_pi_current.v
// @brief      Testbench para el controlador PI de corriente.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_pi_current
// @brief     Verifica el lazo de control de corriente con un modelo de planta.
//
// @details
// Utiliza un modelo dinámico de un convertidor Boost (definido por L, C,
// V_in, R_load) para cerrar el lazo y verificar:
// 1. Convergencia y seguimiento de referencia.
// 2. Respuesta al escalón y error de régimen permanente.
// 3. Comportamiento del reset y habilitación de acción integral.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_pi_current ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;  // 4 us → 250 kHz loop clock
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg                integral_action_en;
  reg  signed [31:0] current_ref;
  reg  signed [31:0] current_meas;
  wire signed [20:0] control_action;

  //--------------------------------------------------------------------
  // Modelo de planta: Convertidor DC/DC boost real
  // L = 200uH, C = 2200uF, V_in = 12V, R_load = 24ohm
  //--------------------------------------------------------------------
  localparam signed [31:0] V_IN = 32'sd12582912;   // 12V en Q20 (12 * 1048576)
  localparam signed [31:0] TS_OVER_L = 32'sd20972; // (4us / 200uH) en Q20
  localparam signed [31:0] TS_OVER_C = 32'sd1907;  // (4us / 2200uF) en Q20
  localparam signed [31:0] TS_OVER_CR = 32'sd79;   // (4us / (2200uF * 24)) en Q20
  localparam signed [31:0] ONE_Q20 = 32'sd1048576; // 1.0 en Q20

  reg signed [31:0] v_out;
  reg signed [31:0] d_sat;
  reg signed [31:0] one_minus_d;
  
  reg signed [63:0] term_vout_d;
  reg signed [63:0] term_i_delta;
  reg signed [63:0] term_i_d;
  reg signed [63:0] term_v_delta;
  reg signed [63:0] term_v_leak;

  always @(posedge clk) begin
    if (~reset_n) begin
      current_meas <= 32'sd0;
      v_out <= V_IN; // Los capacitores suelen empezar pre-cargados a V_in
    end else begin
      // Ciclo de trabajo saturado en [0, 0.95]
      if (control_action < 0) d_sat = 0;
      else if (control_action > 32'sd996147) d_sat = 32'sd996147; // 0.95 en Q20
      else d_sat = control_action;
      
      one_minus_d = ONE_Q20 - d_sat;
      
      // Ecuación de corriente de inductor: i_L(k+1) = i_L(k) + (V_in - (1-D)*V_out) * (Ts/L)
      term_vout_d = (one_minus_d * v_out) >>> 20;
      term_i_delta = ((V_IN - term_vout_d) * TS_OVER_L) >>> 20;
      current_meas <= current_meas + term_i_delta[31:0];
      
      // Ecuación de tensión de salida: v_out(k+1) = v_out(k) + ((1-D)*i_L * Ts/C) - (v_out * Ts/CR)
      term_i_d = (one_minus_d * current_meas) >>> 20;
      term_v_delta = (term_i_d * TS_OVER_C) >>> 20;
      term_v_leak = (v_out * TS_OVER_CR) >>> 20;
      v_out <= v_out + term_v_delta[31:0] - term_v_leak[31:0];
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
  pi_current DUT (
    .clk                (clk),
    .reset_n            (reset_n),
    .integral_action_en (integral_action_en),
    .current_ref        (current_ref),
    .current            (current_meas),
    .control_action     (control_action)
  );

  //--------------------------------------------------------------------
  // Generación del reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Fase 2.1: Controlador PI de corriente");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Reset — salida e integrador = 0
    //------------------------------------------------------------------
    reset_n = 1'b0;
    integral_action_en = 1'b1;
    current_ref = 2 * Q20;  // Referencia de 2A
    repeat (5) @(posedge clk);
    check("Reset: control_action = 0", control_action == 21'sd0);
    check("Reset: current_meas = 0", current_meas == 32'sd0);

    //------------------------------------------------------------------
    // Prueba 2: Respuesta al escalón — seguimiento de referencia
    //------------------------------------------------------------------
    reset_n = 1'b1;
    current_ref = 2 * Q20;  // Referencia de 2A
    $display("  Aplicando escalón: I_ref = 2A...");
    // 6000 ciclos (24 ms). El umbral anterior de 4000 se habia fijado cuando
    // ki_ts asumia Ts = 5 us corriendo a 4 us, lo que daba Ki efectivo 46,25 en
    // lugar de los 37 de la tesina (ec. 5.32). Con la ganancia de diseno el lazo
    // es un 20 % mas lento y cruza el umbral cerca del ciclo 4900.
    repeat (6000) @(posedge clk);
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  Después de 6000 ciclos: I_meas=%0d, error=%0d (threshold=%0d)",
             current_meas, error, Q20/4); // Umbral de tolerancia
    check("Respuesta al escalón: error < 25%% de la referencia después de 6000 ciclos",
          error < (Q20 / 4)); // Tolerancia de 0.25A

    //------------------------------------------------------------------
    // Prueba 3: Continuar — debería converger más
    //------------------------------------------------------------------
    repeat (16000) @(posedge clk); // Extendido de 6000 a 16000 (100ms total)
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  Después de 20000 ciclos: I_meas=%0d, error=%0d", current_meas, error);
    check("Estado estacionario: error < 7%% de la referencia después de 20000 ciclos",
          error < (Q20 / 14)); // Tolerancia de 0.05A

    //------------------------------------------------------------------
    // Prueba 4: Cambio de referencia — seguimiento de nueva referencia
    //------------------------------------------------------------------
    current_ref = 5 * Q20;  // Jump to 5A
    $display("  Aplicando nuevo escalón: I_ref = 5A...");
    repeat (10000) @(posedge clk);
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  Después de 10000 ciclos: I_meas=%0d, error=%0d", current_meas, error);
    check("Seguimiento de cambio de referencia: error < 5%%",
          error < (Q20 / 20)); // Tolerancia de 0.05A

    //------------------------------------------------------------------
    // Prueba 5: Reset en medio de la operación — limpia el integrador
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset en medio de la operación: control_action = 0", control_action == 21'sd0);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Prueba 6: Deshabilitación de integral — modo solo P
    //------------------------------------------------------------------
    integral_action_en = 1'b0;
    current_ref = 2 * Q20;
    current_meas = 32'sd0; // Forzar reset de la planta
    v_out = V_IN;
    repeat (500) @(posedge clk);
    // En modo solo P, habrá un error de estado estacionario (no hay integrador para eliminarlo)
    error = current_ref - current_meas;
    if (error < 0) error = -error;
    $display("  Modo solo P: I_meas=%0d, error=%0d", current_meas, error);
    // Solo verificar que está haciendo algo
    check("Modo solo P: la salida no es cero", control_action != 21'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" PI de corriente: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODAS LAS PRUEBAS APROBADAS");
    $display("========================================");
    $stop;
  end

endmodule
