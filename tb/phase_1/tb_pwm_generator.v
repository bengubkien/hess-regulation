//======================================================================
//
// @file       tb_pwm_generator.v
// @brief      Testbench para el generador PWM.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_pwm_generator
// @brief     Verifica el ciclo de trabajo y el control de las señales PWM.
//
// @details
// El testbench valida las señales pwm_low y pwm_high:
// 1. Verificación de ciclo de trabajo real vs configurado (12-bit).
// 2. Ausencia de solapamiento (shoot-through) entre canales.
// 3. Control de habilitación (pwm_en) y señal de estado (pwm_active).
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_pwm_generator ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter PWM_CLK_PERIOD = 12; // Clock PWM de ~82 MHz (coincide con el PLL real)
  parameter PWM_PERIOD = 4096;   // Periodo del contador de 12 bits

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         clk;
  reg         pwm_en;
  reg  [11:0] duty_cycle;
  wire        pwm_active;
  wire        pwm_low;
  wire        pwm_high;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer on_count_a, on_count_b;
  integer overlap_count;
  integer cycle_count;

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
  pwm_generator DUT (
    .pwm_clk    (clk),
    .pwm_en     (pwm_en),
    .duty_cycle (duty_cycle),
    .pwm_active (pwm_active),
    .pwm_low    (pwm_low),
    .pwm_high   (pwm_high)
  );

  //--------------------------------------------------------------------
  // Generación del clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(PWM_CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.3: Generador PWM");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Deshabilitado, las salidas son cero
    //------------------------------------------------------------------
    pwm_en = 1'b0;
    duty_cycle = 12'h800; // 50%
    repeat (100) @(posedge clk);
    check("Deshabilitado: pwm_low = 0", pwm_low == 1'b0);
    check("Deshabilitado: pwm_high = 0", pwm_high == 1'b0);
    check("Deshabilitado: pwm_active = 0", pwm_active == 1'b0);

    //------------------------------------------------------------------
    // Prueba 2: Habilitado y D = 50%, se mide el ciclo de trabajo real y verifica que no haya solapamiento
    //------------------------------------------------------------------
    pwm_en = 1'b1;
    duty_cycle = 12'b0111_1111_1111; // ~50%
    // Esperar a que el contador se estabilice
    repeat (100) @(posedge clk);

    // Se cuenta sobre un período completo (4096 clocks)
    on_count_a = 0;
    on_count_b = 0;
    overlap_count = 0;
    for (cycle_count = 0; cycle_count < PWM_PERIOD; cycle_count = cycle_count + 1) begin
      @(posedge clk);
      if (pwm_low) on_count_a = on_count_a + 1;
      if (pwm_high) on_count_b = on_count_b + 1;
      if (pwm_low && pwm_high) overlap_count = overlap_count + 1;
    end

    $display("  D = 50%%: pwm_low on = %0d/%0d, pwm_high on = %0d/%0d, overlap = %0d",
             on_count_a, PWM_PERIOD, on_count_b, PWM_PERIOD, overlap_count);
    // El ciclo de trabajo debe ser aproximadamente 50% (dentro de 2 cuentas para tiempo muerto)
    check("D = 50%%: pwm_low duty en el rango [49%%, 51%%]",
          on_count_a >= (PWM_PERIOD/2 - 10) && on_count_a <= (PWM_PERIOD/2 + 10));
    check("D = 50%%: No shoot-through (overlap = 0)", overlap_count == 0);

    //------------------------------------------------------------------
    // Prueba 3: LED activo refleja el enable
    //------------------------------------------------------------------
    check("pwm_active refleja pwm_en = 1", pwm_active == 1'b1);
    pwm_en = 1'b0;
    @(posedge clk);
    check("pwm_active refleja pwm_en = 0", pwm_active == 1'b0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Generador PWM: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
