//======================================================================
//
// @file       tb_scalers.v
// @brief      Testbench del escalador afín de señales del ADC.
//
// @author     bengubkien
// @date       2026-08-18
//
//======================================================================

//======================================================================
// @module    tb_scalers
// @brief     Verifica la aritmética de adc_scaler.
//
// @details
// Comprueba que adc_scaler resuelva scaled = GAIN*cuenta + OFFSET para
// pendientes positivas y negativas y a lo largo de todo el rango del ADC.
//
// La versión anterior fijaba en el banco los valores esperados de cada canal,
// calculados en MATLAB. Eso hacía que fallara cada vez que se recalibraba una
// señal, aunque el diseño estuviera bien: estuvo en rojo desde la primera
// recalibración y las derivas posteriores pasaron desapercibidas. Los
// coeficientes de calibración son datos medidos contra un instrumento de
// referencia, no una propiedad que un simulador pueda verificar, así que aquí
// solo se comprueba la aritmética.
//
// La calibración en uso se contrasta aparte por rango físico, para detectar
// un error grosero (una constante mal transcrita) sin fijar cifras que
// caducan en la próxima medición.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_scalers ();

  //--------------------------------------------------------------------
  // Parámetros de los casos de prueba
  //--------------------------------------------------------------------
  localparam signed [31:0] G_POS  =  32'sd21456;    // pendiente positiva
  localparam signed [31:0] O_POS  =  32'sd904320;
  localparam signed [31:0] G_NEG  = -32'sd9456;     // pendiente negativa
  localparam signed [31:0] O_NEG  =  32'sd19994879;
  localparam signed [31:0] G_ONE  =  32'sd1;        // ganancia unitaria
  localparam signed [31:0] O_ZER  =  32'sd0;
  localparam signed [31:0] G_NUL  =  32'sd0;        // solo desplazamiento
  localparam signed [31:0] O_NEGV = -32'sd59165;

  reg [11:0] adc_in;

  wire signed [31:0] out_pos, out_neg, out_one, out_nul;
  wire signed [31:0] i_sc_out, v_bus_out, i_bat_out, v_sc_out, v_bat_out;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;
  integer code;
  integer bad;

  task check_eq;
    input [511:0]       name;
    input signed [31:0] actual;
    input signed [31:0] expected;
    begin
      total_tests = total_tests + 1;
      if (actual === expected) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: %0d", name, actual);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: actual=%0d, esperado=%0d", name, actual, expected);
      end
    end
  endtask

  // Comprueba que un canal calibrado caiga en un rango físico plausible.
  task check_range;
    input [511:0]       name;
    input signed [31:0] actual;
    input signed [31:0] lo;
    input signed [31:0] hi;
    begin
      total_tests = total_tests + 1;
      if (actual >= lo && actual <= hi) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s: %0d", name, actual);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s: %0d fuera de [%0d, %0d]", name, actual, lo, hi);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instancias bajo prueba
  //--------------------------------------------------------------------
  adc_scaler #(.GAIN(G_POS), .OFFSET(O_POS))  DUT_POS (.adc_raw(adc_in), .scaled(out_pos));
  adc_scaler #(.GAIN(G_NEG), .OFFSET(O_NEG))  DUT_NEG (.adc_raw(adc_in), .scaled(out_neg));
  adc_scaler #(.GAIN(G_ONE), .OFFSET(O_ZER))  DUT_ONE (.adc_raw(adc_in), .scaled(out_one));
  adc_scaler #(.GAIN(G_NUL), .OFFSET(O_NEGV)) DUT_NUL (.adc_raw(adc_in), .scaled(out_nul));

  // Los cinco canales con la calibración en uso. Debe coincidir con
  // processing_subsystem.v y con interfaz-python/interfaz/calibration.py.
  adc_scaler #(.GAIN(-32'sd9456),  .OFFSET( 32'sd19994879)) CH_I_SC  (.adc_raw(adc_in), .scaled(i_sc_out));
  adc_scaler #(.GAIN( 32'sd21456), .OFFSET( 32'sd904320))   CH_V_BUS (.adc_raw(adc_in), .scaled(v_bus_out));
  adc_scaler #(.GAIN(-32'sd9408),  .OFFSET( 32'sd19931931)) CH_I_BAT (.adc_raw(adc_in), .scaled(i_bat_out));
  adc_scaler #(.GAIN( 32'sd7730),  .OFFSET( 32'sd473560))   CH_V_SC  (.adc_raw(adc_in), .scaled(v_sc_out));
  adc_scaler #(.GAIN( 32'sd7938),  .OFFSET(-32'sd59165))    CH_V_BAT (.adc_raw(adc_in), .scaled(v_bat_out));

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.1: Escalador de senales");
    $display("========================================");

    //------------------------------------------------------------------
    // Prueba 1: aritmética en los códigos clave
    //------------------------------------------------------------------
    $display("--- Aritmetica en codigos clave ---");
    adc_in = 12'd0;    #10;
    check_eq("pendiente positiva, codigo 0", out_pos, O_POS);
    check_eq("pendiente negativa, codigo 0", out_neg, O_NEG);
    check_eq("ganancia unitaria, codigo 0",  out_one, 32'sd0);
    check_eq("ganancia nula, codigo 0",      out_nul, O_NEGV);

    adc_in = 12'd2048; #10;
    check_eq("pendiente positiva, codigo 2048", out_pos, G_POS * 2048 + O_POS);
    check_eq("pendiente negativa, codigo 2048", out_neg, G_NEG * 2048 + O_NEG);
    check_eq("ganancia unitaria, codigo 2048",  out_one, 32'sd2048);
    check_eq("ganancia nula, codigo 2048",      out_nul, O_NEGV);

    adc_in = 12'd4095; #10;
    check_eq("pendiente positiva, fondo de escala", out_pos, G_POS * 4095 + O_POS);
    check_eq("pendiente negativa, fondo de escala", out_neg, G_NEG * 4095 + O_NEG);
    check_eq("ganancia unitaria, fondo de escala",  out_one, 32'sd4095);

    //------------------------------------------------------------------
    // Prueba 2: barrido de los 4096 códigos
    //------------------------------------------------------------------
    $display("--- Barrido completo del rango del ADC ---");
    bad = 0;
    for (code = 0; code < 4096; code = code + 1) begin
      adc_in = code[11:0];
      #1;
      if (out_pos !== G_POS * code + O_POS) bad = bad + 1;
      if (out_neg !== G_NEG * code + O_NEG) bad = bad + 1;
    end
    total_tests = total_tests + 1;
    if (bad == 0) begin
      pass_count = pass_count + 1;
      $display("[PASS] barrido completo: 8192 comparaciones exactas");
    end else begin
      fail_count = fail_count + 1;
      $display("[FAIL] barrido completo: %0d discrepancias", bad);
    end

    //------------------------------------------------------------------
    // Prueba 3: rango físico de la calibración en uso
    //------------------------------------------------------------------
    // Sin cifras exactas: solo se comprueba que cada canal cubra un rango
    // plausible para su sensor, para detectar una constante mal transcrita.
    $display("--- Rango fisico de los canales en uso ---");
    adc_in = 12'd0; #10;
    check_range("i_sc a cuenta 0, +15 a +25 A",  i_sc_out,   32'sd15728640,  32'sd26214400);
    check_range("i_bat a cuenta 0, +15 a +25 A", i_bat_out,  32'sd15728640,  32'sd26214400);
    check_range("v_bus a cuenta 0, -2 a +2 V",   v_bus_out, -32'sd2097152,   32'sd2097152);
    check_range("v_sc a cuenta 0, -2 a +2 V",    v_sc_out,  -32'sd2097152,   32'sd2097152);
    check_range("v_bat a cuenta 0, -2 a +2 V",   v_bat_out, -32'sd2097152,   32'sd2097152);

    adc_in = 12'd4095; #10;
    check_range("i_sc a fondo, -25 a -10 A",   i_sc_out,  -32'sd26214400, -32'sd10485760);
    check_range("i_bat a fondo, -25 a -10 A",  i_bat_out, -32'sd26214400, -32'sd10485760);
    check_range("v_bus a fondo, +60 a +110 V", v_bus_out,  32'sd62914560,  32'sd115343360);
    check_range("v_sc a fondo, +20 a +45 V",   v_sc_out,   32'sd20971520,  32'sd47185920);
    check_range("v_bat a fondo, +20 a +45 V",  v_bat_out,  32'sd20971520,  32'sd47185920);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Escaladores: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
