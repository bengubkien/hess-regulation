//======================================================================
//
// @file       tb_s_sc.v
// @brief      Testbench para el calculador de superficie s_sc.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_s_sc
// @brief     Verifica el cálculo de la superficie de deslizamiento del supercapacitor.
//
// @details
// Valida el módulo s_sc comprobando la combinación de errores de tensión
// del bus y corriente del supercapacitor para el control STC.
// Se verifican condiciones de error nulo, error unitario de tensión y
// error unitario de corriente.
//
//======================================================================
`timescale 1ns / 1ps

module tb_s_sc;

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  localparam Q20 = 1 << 20;


  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg signed [31:0] v_bus, v_bus_ref, i_sc_ref, i_sc;
  wire signed [31:0] s_sc_val;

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
  s_sc DUT (
    .v_bus(v_bus), .v_bus_ref(v_bus_ref), 
    .i_sc_ref(i_sc_ref), .i_sc(i_sc), 
    .s_sc(s_sc_val)
  );

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("=======================================================");
    $display(" Fase 1.8: Superficie de deslizamiento de supercapacitores");
    $display("=======================================================");

    //------------------------------------------------------------------
    // Prueba 1: Errores nulos, s_sc debe ser cero
    //------------------------------------------------------------------
    v_bus = 0; v_bus_ref = 0; i_sc_ref = 0; i_sc = 0;
    #10;
    check("T1 (Ceros): s_sc == 0.0", s_sc_val == 32'sd0);
    
    //------------------------------------------------------------------
    // Prueba 2: Solo error de tensión
    //------------------------------------------------------------------
    v_bus = 25 * Q20; v_bus_ref = 24 * Q20; i_sc_ref = 0; i_sc = 0;
    #10;
    check("T2 (Error V): s_sc == 1.0", s_sc_val == 1 * Q20);
    
    //------------------------------------------------------------------
    // Prueba 3: Solo error de corriente
    //------------------------------------------------------------------
    v_bus = 0; v_bus_ref = 0; i_sc_ref = 0; i_sc = 10 * Q20;
    #10;
    check("T3 (Error I): s_sc == 1.0", s_sc_val == 1 * Q20);
    
    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_sc Surface: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end
endmodule
