//======================================================================
//
// @file       tb_duty_cycle_calculator.v
// @brief      Testbench para el calculador de ciclo de trabajo.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_duty_cycle_calculator
// @brief     Verifica la suma y saturación de las acciones FF y FB.
//
// @details
// Valida el módulo duty_cycle_calculator comprobando que la salida D
// sea la suma de la prealimentación (D_ff) y el lazo de realimentación (D_fb).
// Se verifica la saturación en el rango de 0% a aproximadamente 90%.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_duty_cycle_calculator ();

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         [11:0] duty_cycle_ff;   // ufix12_En12 (feedforward)
  reg  signed [20:0] duty_cycle_fb;   // sfix21_En20 (feedback)
  wire        [11:0] duty_cycle_final; // ufix12

  //--------------------------------------------------------------------
  // Infraestructura de prueba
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
  duty_cycle_calculator DUT (
    .duty_cycle_ff    (duty_cycle_ff),
    .duty_cycle_fb    (duty_cycle_fb),
    .duty_cycle_final (duty_cycle_final)
  );

  //--------------------------------------------------------------------
  // Secuencia de prueba
  //--------------------------------------------------------------------

  initial begin
    $display("========================================");
    $display(" Fase 2.4: Calculador de ciclo de trabajo");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Entradas en cero → salida en cero
    //-------b-----------------------------------------------------------
    duty_cycle_ff = 12'd0;
    duty_cycle_fb = 21'sd0;
    #20;
    $display("  FF=0, FB=0: D=%0d", duty_cycle_final);
    check("Entradas nulas → D = 0", duty_cycle_final == 12'd0);

    //------------------------------------------------------------------
    // Prueba 2: FF = 50%, FB = 0 → D ≈ 50%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1000_0000_0000; // 0.5 en ufix12_En12 = 2048
    duty_cycle_fb = 21'sd0;
    #20;
    $display("  FF=0.5, FB=0: D=%0d (esperado ~2048 escalado)", duty_cycle_final);
    check("FF=50%%, FB=0: D > 0", duty_cycle_final > 12'd0);

    //------------------------------------------------------------------
    // Prueba 3: FF = 50%, FB = -0.4 → D ≈ 10%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1000_0000_0000; // 0.5
    duty_cycle_fb = -21'sd419430;       // -0.4 en sfix21_En20
    #20;
    $display("  FF=0.5, FB=-0.4: D=%0d (debería ser pequeño)", duty_cycle_final);
    check("FF+FB con FB negativo: D < FF solo", duty_cycle_final < 12'd2048);

    //------------------------------------------------------------------
    // Prueba 4: Saturación positiva — total > 90%
    //------------------------------------------------------------------
    duty_cycle_ff = 12'b1111_1111_1111; // ~1.0
    duty_cycle_fb = 21'sd524288;        // +0.5 en sfix21_En20
    #20;
    $display("  Prueba de overflow: D=%0d (max=3686=~90%%)", duty_cycle_final);
    check("Saturación positiva: D <= 3686 (90%%)", duty_cycle_final <= 12'd3686);

    //------------------------------------------------------------------
    // Prueba 5: Feedback negativo exceede FF → D = 0 (clamping)
    //------------------------------------------------------------------
    duty_cycle_ff = 12'd0;
    duty_cycle_fb = -21'sd524288; // -0.5
    #20;
    $display("  Suma negativa: D=%0d (debería ser 0)", duty_cycle_final);
    check("Clamping negativo: D = 0", duty_cycle_final == 12'd0);

    //------------------------------------------------------------------
    // Resumen  
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Calculador de ciclo de trabajo: %0d/%0d APROBADO", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDO ***", fail_count);
    else
      $display(" TODAS LAS PRUEBAS APROBADAS");
    $display("========================================");
    $stop;
  end

endmodule
