//======================================================================
//
// @file       tb_pi_voltage.v
// @brief      Testbench del PI de tension de supercapacitores.
//
// @author     bengubkien
// @date       2026-08-19
//
//======================================================================

//======================================================================
// @module    tb_pi_voltage
// @brief     Mide directamente Kp y Ki del lazo externo de tension de SC.
//
// @details
// Este lazo es deliberadamente lento: la tesina (seccion 5.4.1) especifica
// una dinamica "del orden de los minutos" para no maltratar las baterias de
// litio. Por eso no se verifica en lazo cerrado: alcanzar el regimen
// permanente exigiria simular minutos de tiempo, y una prueba de unos pocos
// miles de ciclos solo puede comprobar que la salida se mueve, no que las
// ganancias sean las correctas.
//
// La version anterior hacia exactamente eso y daba 6/6 sobre un controlador
// que tenia la ganancia proporcional truncada a cero y la salida escalada
// 1024 veces. Aqui se mide la caracteristica del controlador en lazo abierto,
// que es lo que si se puede verificar con exactitud:
//
//   - escalon proporcional:  salida(t=0) = Kp * error
//   - rampa integral:        d(salida)/dt = Ki * error
//
// Valores de diseno: Kp = 0.5, Ki = 0.05 (la cuantizacion de ki_ts en Q24
// con Ts = 4 us da 0.0447, el entero mas proximo).
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_pi_voltage ();

  //--------------------------------------------------------------------
  // Parametros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000;              // 4 us -> 250 kHz
  parameter Q20        = 1 << 20;
  parameter real TS    = 4.0e-6;

  // Diseno esperado
  parameter real KP_DIS = 0.5;
  parameter real KI_DIS = 3.0 / 16777216.0 / TS;   // ki_ts / 2^24 / Ts = 0.0447

  //--------------------------------------------------------------------
  // Senales del DUT
  //--------------------------------------------------------------------
  reg                clk = 1'b0;
  reg                reset_n;
  reg  signed [31:0] v_sc_ref;
  reg  signed [31:0] v_sc;
  wire signed [31:0] control_action;

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  integer n;
  integer salida_ini, salida_fin;
  real    kp_medido, ki_medido;

  //--------------------------------------------------------------------
  // Infraestructura
  //--------------------------------------------------------------------
  task check;
    input [511:0] name;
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

  // Deja el integrador en cero y aplica un error constante
  task aplicar_error;
    input signed [31:0] err_q20;
    begin
      reset_n  = 1'b0;
      v_sc_ref = 32'sd0;
      v_sc     = 32'sd0;
      repeat (4) @(posedge clk);
      v_sc_ref = err_q20;
      reset_n  = 1'b1;
      @(posedge clk);
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  pi_voltage DUT (
    .clk           (clk),
    .reset_n       (reset_n),
    .v_sc_ref      (v_sc_ref),
    .v_sc          (v_sc),
    .control_action(control_action)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 2.2: PI de tension de SC");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: reset
    //------------------------------------------------------------------
    reset_n  = 1'b0;
    v_sc_ref = 32'sd10 * Q20;
    v_sc     = 32'sd0;
    repeat (4) @(posedge clk);
    check("Reset: control_action = 0", control_action == 32'sd0);

    //------------------------------------------------------------------
    // Prueba 2: ganancia proporcional
    //------------------------------------------------------------------
    // Con el integrador en cero, la salida inmediata es Kp * error.
    aplicar_error(32'sd1 * Q20);              // error = 1.0 V
    salida_ini = control_action;
    kp_medido  = salida_ini / 1048576.0;      // el error es de 1.0 V
    $display("  Kp medido = %f  (diseno %f)", kp_medido, KP_DIS);
    check("Ganancia proporcional = 0.5",
          kp_medido > 0.49 && kp_medido < 0.51);

    //------------------------------------------------------------------
    // Prueba 3: ganancia integral
    //------------------------------------------------------------------
    // Manteniendo el error, la salida crece a razon de Ki * error.
    n = 100000;                               // 100000 * 4 us = 0.4 s
    repeat (n) @(posedge clk);
    salida_fin = control_action;
    ki_medido  = ((salida_fin - salida_ini) / 1048576.0) / (n * TS);
    $display("  Ki medido = %f  (diseno %f)", ki_medido, KI_DIS);
    check("Ganancia integral ~ 0.045",
          ki_medido > KI_DIS * 0.98 && ki_medido < KI_DIS * 1.02);

    //------------------------------------------------------------------
    // Prueba 4: la dinamica es del orden de los minutos
    //------------------------------------------------------------------
    // Con 1 V de error la referencia de corriente debe tardar mas de un
    // minuto en recorrer 10 A. Si alguien reintroduce el recorte de salida
    // equivocado (x1024) esta comprobacion lo detecta de inmediato.
    $display("  Tiempo para 10 A con 1 V de error: %f s", 10.0 / ki_medido);
    check("Dinamica lenta: mas de 60 s para 10 A", (10.0 / ki_medido) > 60.0);

    //------------------------------------------------------------------
    // Prueba 5: signo
    //------------------------------------------------------------------
    aplicar_error(-32'sd1 * Q20);             // error = -1.0 V
    check("Error negativo produce accion negativa", control_action < 0);

    //------------------------------------------------------------------
    // Prueba 6: reset en medio de la operacion
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (2) @(posedge clk);
    check("Reset durante la operacion: control_action = 0",
          control_action == 32'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" PI de tension: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
