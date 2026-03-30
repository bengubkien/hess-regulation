//======================================================================
//
// @file       tb_scalers.v
// @brief      Testbench para los módulos escaladores de señales.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_scalers
// @brief     Verifica la conversión ADC a punto fijo para todas las señales.
//
// @details
// Este testbench valida los 5 módulos escaladores (i_sc, v_bus, i_bat,
// v_sc, v_bat) comparando las salidas contra valores esperados calculados
// en MATLAB para tres puntos clave del ADC:
// 1. Valor mínimo (0).
// 2. Media escala (2048).
// 3. Fondo de escala (4095).
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_scalers ();

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg  [11:0] adc_in;

  wire signed [31:0] i_sc_out;
  wire signed [31:0] v_bus_out;
  wire signed [31:0] i_bat_out;
  wire signed [31:0] v_sc_out;
  wire signed [31:0] v_bat_out;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check_output;
    input [255:0] name;
    input signed [31:0] actual;
    input signed [31:0] expected;
    input signed [31:0] tolerance;
    begin
      total_tests = total_tests + 1;
      if (actual >= expected - tolerance && actual <= expected + tolerance) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: actual=%0d, expected=%0d (tol=%0d)", name, actual, expected, tolerance);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: actual=%0d, expected=%0d (tol=%0d)", name, actual, expected, tolerance);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  scaler_sc_current DUT_I_SC (
    .i_sc_raw    (adc_in),
    .i_sc_scaled (i_sc_out)
  );

  scaler_load_voltage DUT_V_BUS (
    .v_bus_raw    (adc_in),
    .v_bus_scaled (v_bus_out)
  );

  scaler_bat_current DUT_I_BAT (
    .i_bat_raw    (adc_in),
    .i_bat_scaled (i_bat_out)
  );

  scaler_sc_voltage DUT_V_SC (
    .v_sc_raw    (adc_in),
    .v_sc_scaled (v_sc_out)
  );

  scaler_bat_voltage DUT_V_BAT (
    .v_bat_raw    (adc_in),
    .v_bat_scaled (v_bat_out)
  );

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  // Se prueban 3 valores de ADC: 0, 2048 (media escala), 4095 (fondo de escala).
  // Los valores esperados se calculan manualmente a partir de las ecuaciones del escalador.
  // Tolerancia = 16 LSBs (muy pequeño en Q12.20 ~ 0.000015 unidades físicas)
  localparam TOL = 32'd16;

  initial begin
    $display("========================================");
    $display(" Fase 1.1: Scalers");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: ADC = 0
    //------------------------------------------------------------------
    adc_in = 12'd0;
    #10;
    $display("--- ADC = 0 ---");
    // Valores esperados del script de MATLAB
    check_output("I_SC = 0 ", i_sc_out,   32'sd20114917, TOL);
    check_output("V_BUS = 0 ", v_bus_out,  32'sd82331,    TOL);
    check_output("I_BAT = 0 ", i_bat_out,  32'sd19931931, TOL);
    check_output("V_SC = 0 ", v_sc_out,   -32'sd267281,  TOL);
    check_output("V_BAT = 0 ", v_bat_out,  -32'sd59165,   TOL);

    //------------------------------------------------------------------
    // Prueba 2: ADC = 2048 (media escala)
    //------------------------------------------------------------------
    adc_in = 12'd2048;
    #10;
    $display("--- ADC = 2048 ---");
    check_output("I_SC  ADC=2048", i_sc_out,   32'sd552421,   TOL);
    check_output("V_BUS ADC=2048", v_bus_out,  32'sd44056987, TOL);
    check_output("I_BAT ADC=2048", i_bat_out,  32'sd664347,   TOL);
    check_output("V_SC  ADC=2048", v_sc_out,   32'sd15764463, TOL);
    check_output("V_BAT ADC=2048", v_bat_out,  32'sd16197859, TOL);

    //------------------------------------------------------------------
    // Prueba 3: ADC = 4095 (fondo de escala)
    //------------------------------------------------------------------
    adc_in = 12'd4095;
    #10;
    $display("--- ADC = 4095 ---");
    check_output("I_SC  ADC=4095", i_sc_out,   -32'sd19000523, TOL);
    check_output("V_BUS ADC=4095", v_bus_out,  32'sd88010171,  TOL);
    check_output("I_BAT ADC=4095", i_bat_out,  -32'sd18593829, TOL);
    check_output("V_SC  ADC=4095", v_sc_out,   32'sd31788379,  TOL);
    check_output("V_BAT ADC=4095", v_bat_out,  32'sd32446945,  TOL);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Scalers: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
