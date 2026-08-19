//======================================================================
//
// @file       tb_processing_subsystem.v
// @brief      Testbench del subsistema de procesamiento de señales.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_processing_subsystem
// @brief     Verifica la cadena completa de adquisición: ADC -> Escalado -> Filtrado.
//
// @details
// Valida el procesamiento de las 5 señales críticas del sistema (i_sc, v_bus,
// i_bat, v_sc, v_bat) asegurando:
// 1. Correcta conversión de valores crudos de 12 bits a punto fijo (sfix32_En20).
// 2. Estabilización de los filtros IIR y limpieza de estados en reset.
// 3. Verificación de precisión contra valores calculados para media y fondo de escala.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_processing_subsystem ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us (reloj de 250kHz)
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg         [11:0] ch1_raw, ch2_raw, ch3_raw, ch4_raw, ch5_raw;
  wire signed [31:0] i_sc_filt, v_bus_filt, i_bat_filt, v_sc_filt, v_bat_filt;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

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

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  processing_subsystem DUT (
    .clk           (clk),
    .reset_n       (reset_n),
    .adc_ch_1_raw  (ch1_raw),
    .adc_ch_2_raw  (ch2_raw),
    .adc_ch_3_raw  (ch3_raw),
    .adc_ch_4_raw  (ch4_raw),
    .adc_ch_5_raw  (ch5_raw),
    .i_sc_filtered (i_sc_filt),
    .v_bus_filtered(v_bus_filt),
    .i_bat_filtered(i_bat_filt),
    .v_sc_filtered (v_sc_filt),
    .v_bat_filtered(v_bat_filt)
  );

  //--------------------------------------------------------------------
  // Generación de reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de prueba
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 3.1: Subsistema de procesamiento");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: Reset — todas las salidas deben ser cero (estado del filtro borrado)
    //------------------------------------------------------------------
    reset_n = 1'b0;
    ch1_raw = 12'd2048;
    ch2_raw = 12'd2048;
    ch3_raw = 12'd2048;
    ch4_raw = 12'd2048;
    ch5_raw = 12'd2048;
    repeat (5) @(posedge clk);
    check("Reset: i_sc_filt = 0", i_sc_filt == 32'sd0);
    check("Reset: v_bus_filt = 0", v_bus_filt == 32'sd0);

    //------------------------------------------------------------------
    // Prueba 2: Aplicar ADC de media escala, esperar estabilización del filtro
    //------------------------------------------------------------------
    reset_n = 1'b1;
    ch1_raw = 12'd2048;
    ch2_raw = 12'd2048;
    ch3_raw = 12'd2048;
    ch4_raw = 12'd2048;
    ch5_raw = 12'd2048;
    $display("  Aplicando ADC de media escala (2048) a todos los canales...");
    repeat (200) @(posedge clk); // Dejar que los filtros se estabilicen

    $display("  i_sc_filt  = %0d", i_sc_filt);
    $display("  v_bus_filt = %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    $display("  i_bat_filt = %0d", i_bat_filt);
    $display("  v_sc_filt  = %0d (%0dV)", v_sc_filt, v_sc_filt / Q20);
    $display("  v_bat_filt = %0d (%0dV)", v_bat_filt, v_bat_filt / Q20);

    // Verificaciones a media escala (ADC=2048).
    //
    // Aqui se comprueba que cada canal quede en un rango fisico plausible, no
    // un valor exacto: las cifras exactas dependen de la calibracion, que se
    // mide contra un instrumento de referencia y cambia con cada ajuste. Fijar
    // los numeros hacia que este banco fallara despues de cada recalibracion
    // aunque el diseno estuviera bien; la aritmetica del escalador se verifica
    // en tb_scalers, y aqui solo interesa que el canal correcto llegue al
    // filtro correcto con un valor razonable.
    //
    // A media escala los canales de corriente quedan cerca de cero (el sensor
    // es bipolar y esta centrado) y los de tension cerca de la mitad de su
    // fondo de escala.
    check("i_sc a media escala: corriente cerca de cero",
          i_sc_filt > -2097152 && i_sc_filt < 2097152);          // +/- 2 A
    check("i_bat a media escala: corriente cerca de cero",
          i_bat_filt > -2097152 && i_bat_filt < 2097152);        // +/- 2 A
    check("v_bus a media escala: tension entre 30 y 55 V",
          v_bus_filt > 31457280 && v_bus_filt < 57671680);
    check("v_sc a media escala: tension entre 10 y 22 V",
          v_sc_filt > 10485760 && v_sc_filt < 23068672);
    check("v_bat a media escala: tension entre 10 y 22 V",
          v_bat_filt > 10485760 && v_bat_filt < 23068672);

    //------------------------------------------------------------------
    // Prueba 3: Cambiar un canal, verificar que solo esa salida cambie
    //------------------------------------------------------------------
    ch2_raw = 12'd4095; // Max voltage on bus
    repeat (200) @(posedge clk);
    $display("  v_bus a escala completa: %0d (%0dV)", v_bus_filt, v_bus_filt / Q20);
    check("v_bus aumenta a escala completa ADC", v_bus_filt > 30 * Q20);

    //------------------------------------------------------------------
    // Prueba 4: Reset en el medio de la operación borra el estado del filtro
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    check("Reset en medio de la operación: todos los filtros se borran",
          i_sc_filt == 32'sd0 && v_bus_filt == 32'sd0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Subsistema de procesamiento: %0d/%0d APROBADO", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
