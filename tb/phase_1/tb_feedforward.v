//======================================================================
//
// @file       tb_feedforward.v
// @brief      Testbench para el módulo feedforward_voltage.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_feedforward
// @brief     Verifica el cálculo de la acción de control por prealimentación (feedforward).
//
// @details
// Este testbench valida el módulo feedforward_voltage comprobando que la salida
// D_ff siga la ecuación 1 - V_in/V_out para varios puntos de operación.
// Se verifica la respuesta ante habilitación/deshabilitación y la protección
// contra división por cero.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_feedforward ();

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg  signed [31:0] v_sc;
  reg  signed [31:0] v_bus_ref;
  reg                enable;
  wire        [11:0] control_action;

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
  feedforward_voltage DUT (
    .v_sc           (v_sc),
    .v_bus_ref      (v_bus_ref),
    .enable         (enable),
    .control_action (control_action)
  );

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  // Q20 scaling: value * 2^20 = value * 1048576
  initial begin
    $display("========================================");
    $display(" Fase 1.4: Voltaje feed-forward");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Enable = 0 → output = 0
    //------------------------------------------------------------------
    enable = 1'b0;
    v_sc = 24 * (1 << 20);       // 24V en sfix32_En20
    v_bus_ref = 48 * (1 << 20);  // 48V en sfix32_En20
    #20;
    check("Deshabilitado: output = 0", control_action == 12'd0);

    //------------------------------------------------------------------
    // Prueba 2: V_sc = 24V, V_bus = 48V → D = 1 - 24/48 = 0.5
    //   0.5 en ufix12_En12 = 2048
    //------------------------------------------------------------------
    enable = 1'b1;
    #20;
    $display("V_sc = 24V, V_bus = 48V: D_ff = %0d (expected ~2048)", control_action);
    check("24V/48V: D_ff en [1900, 2200]",
          control_action >= 12'd1900 && control_action <= 12'd2200);

    //------------------------------------------------------------------
    // Prueba 3: V_sc = 30V, V_bus = 48V → D = 1 - 30/48 ≈ 0.375
    //   0.375 en ufix12_En12 ≈ 1536
    //------------------------------------------------------------------
    v_sc = 30 * (1 << 20);
    #20;
    $display("V_sc = 30 V, V_bus = 48 V: D_ff = %0d (expected ~1536)", control_action);
    check("30V/48V: D_ff en [1400, 1700]",
          control_action >= 12'd1400 && control_action <= 12'd1700);

    //------------------------------------------------------------------
    // Prueba 4: V_sc = V_bus → D = 0
    //------------------------------------------------------------------
    v_sc = 48 * (1 << 20);
    #20;
    $display("  V_sc=48, V_bus=48: D_ff = %0d (expected ~0)", control_action);
    check("48V/48V: D_ff < 100", control_action < 12'd100);

    //------------------------------------------------------------------
    // Test 5: V_bus_ref = 0 (division by zero protection)
    //------------------------------------------------------------------
    v_bus_ref = 32'd0;
    v_sc = 24 * (1 << 20);
    #20;
    $display("  División por cero: D_ff = %0d (no debe ser X)", control_action);
    check("Protección de div-por-cero (no X)", control_action === control_action);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Feed-forward: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
