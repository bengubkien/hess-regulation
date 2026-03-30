//======================================================================
//
// @file       tb_iir_filter.v
// @brief      Testbench para el módulo de filtro IIR.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_iir_filter
// @brief     Verifica el comportamiento dinámico y estático del filtro IIR.
//
// @details
// El testbench valida:
// 1. Respuesta al escalón (convergencia a valor final).
// 2. Comportamiento del reset (limpieza de registros internos).
// 3. Atenuación en alta frecuencia (verificación de pasabajos).
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_iir_filter ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us → 250 kHz loop clock
  parameter Q20 = 1 << 20;    // 2^20 para scaling de sfix32_En20

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset;
  reg  signed [31:0] signal_in;
  wire signed [31:0] filtered_out;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer i;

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
  iir_filter DUT (
    .clk             (clk),
    .reset           (reset),
    .signal          (signal_in),
    .filtered_signal (filtered_out)
  );

  //--------------------------------------------------------------------
  // Generación del clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  reg signed [31:0] step_value;
  reg signed [31:0] settled_value;
  reg signed [31:0] error;

  initial begin
    $display("========================================");
    $display(" Fase 1.2: Filtro IIR");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Reset limpia la salida
    //------------------------------------------------------------------
    reset = 1'b1;
    signal_in = 10 * Q20; // 10.0 en punto fijo
    repeat (5) @(posedge clk);
    check("Reset limpia la salida", filtered_out == 32'd0);

    //------------------------------------------------------------------
    // Test 2: Respuesta escalonada — la salida converge a la entrada
    //------------------------------------------------------------------
    reset = 1'b0;
    step_value = 10 * Q20; // 10.0
    signal_in = step_value;
    repeat (200) @(posedge clk); // Esperar a que se estabilice (~20 constantes de tiempo)
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Respuesta escalonada: entrada = %0d, salida = %0d, error = %0d", step_value, settled_value, error);
    // El error debe ser < 1% de la entrada = 0.1 * 2^20 ≈ 104858
    check("Respuesta escalonada se estabiliza dentro del 1%%", error < 32'sd104858);

    //------------------------------------------------------------------
    // Test 3: Escalón negativo — la salida sigue a la entrada negativa
    //------------------------------------------------------------------
    step_value = -5 * Q20; // -5.0
    signal_in = step_value;
    repeat (200) @(posedge clk);
    settled_value = filtered_out;
    error = (settled_value > step_value) ? settled_value - step_value : step_value - settled_value;
    $display("  Escalón negativo: entrada = %0d, salida = %0d, error = %0d", step_value, settled_value, error);
    check("Escalón negativo se estabiliza dentro del 1%%", error < 32'sd52429);

    //------------------------------------------------------------------
    // Test 4: Reset en medio de la operación limpia el estado
    //------------------------------------------------------------------
    reset = 1'b1;
    @(posedge clk);
    @(posedge clk);
    check("Reset en medio de la operación limpia la salida", filtered_out == 32'd0);
    reset = 1'b0;

    //------------------------------------------------------------------
    // Test 5: El filtro atenúa la entrada de alta frecuencia
    //------------------------------------------------------------------
    // Aplicar señal alternante (frecuencia Nyquist/2), verificar que la amplitud de salida
    // sea menor que la amplitud de entrada después de la estabilización
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = 10 * Q20;
    repeat (5) @(posedge clk);
    signal_in = -10 * Q20;
    repeat (5) @(posedge clk);
    // La amplitud de salida debe ser mucho menor que 10*Q20
    check("Atenuación de alta frecuencia: la salida es menor al 50%% de la entrada",
      (filtered_out < 5 * Q20) && (filtered_out > -5 * Q20));

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Filtro IIR: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
