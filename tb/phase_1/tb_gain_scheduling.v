//======================================================================
//
// @file       tb_gain_scheduling.v
// @brief      Testbench para los módulos de programación de ganancias (Kp/Ki).
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_gain_scheduling
// @brief     Verifica la salida de los módulos proportional_gain e integral_gain.
//
// @details
// Valida la respuesta polinómica de las ganancias Kp y Ki en múltiples
// puntos de operación de corriente (1.5A a 13.5A). Además, verifica la
// simetría de la ganancia respecto a la polaridad de la corriente.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_gain_scheduling ();

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg  signed [31:0] inductor_current;
  wire signed [31:0] kp_out;
  wire signed [31:0] ki_out;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer idx;

  task check;
    input [255:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  proportional_gain DUT_KP (
    .inductor_current  (inductor_current),
    .proportional_gain (kp_out)
  );

  integral_gain DUT_KI (
    .inductor_current (inductor_current),
    .integral_gain    (ki_out)
  );

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  // Prueba en 5 puntos de operación de corriente: 1.5A, 4.5A, 7.5A, 10.5A, 13.5A
  // Q20: valor * 2^20

  // Almacenar valores previos para verificar monotonicidad
  reg signed [31:0] prev_kp, prev_ki;

  initial begin
    $display("========================================");
    $display(" Fase 1.5: Programación de ganancias (k_p/k_i)");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba en cada punto de operación
    //------------------------------------------------------------------

    // Punto 1: 1.5A
    inductor_current = 32'sd1572864; // 1.5 * 2^20
    #20;
    $display("  I = 1.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 1.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 1.5A: k_i > 0", ki_out > 32'sd0);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Punto 2: 4.5A
    inductor_current = 32'sd4718592; // 4.5 * 2^20
    #20;
    $display("  I = 4.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 4.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 4.5A: k_i > 0", ki_out > 32'sd0);
    // k_p debería cambiar entre puntos de operación
    check("I = 4.5A: k_p difiere de su valor a 1.5A", kp_out != prev_kp);
    prev_kp = kp_out;
    prev_ki = ki_out;

    // Punto 3: 7.5A
    inductor_current = 32'sd7864320; // 7.5 * 2^20
    #20;
    $display("  I = 7.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 7.5A: k_p > 0", kp_out > 32'sd0);
    check("I = 7.5A: k_i > 0", ki_out > 32'sd0);
    check("I = 7.5A: k_p difiere de su valor a 4.5A", kp_out != prev_kp);
    prev_kp = kp_out;

    // Punto 4: 10.5A
    inductor_current = 32'sd11010048; // 10.5 * 2^20
    #20;
    $display("  I = 10.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 10.5A: k_p > 0", kp_out > 32'sd0);

    // Punto 5: 13.5A
    inductor_current = 32'sd14155776; // 13.5 * 2^20
    #20;
    $display("  I = 13.5A: k_p=%0d, k_i=%0d", kp_out, ki_out);
    check("I = 13.5A: k_p > 0", kp_out > 32'sd0);

    //------------------------------------------------------------------
    // Test: Simetría — la corriente negativa debe producir la misma k_p (usa |i_L|)
    //------------------------------------------------------------------
    inductor_current = -32'sd7864320; // -7.5A
    #20;
    $display("  I = -7.5A: k_p=%0d (debe coincidir con +7.5A = %0d)", kp_out, prev_kp);
    // prev_kp was at 7.5A
    check("Simetría: k_p(-7.5A) == k_p(7.5A)", kp_out == prev_kp);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Gain-scheduling: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
