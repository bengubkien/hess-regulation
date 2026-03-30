//======================================================================
//
// @file       tb_s_bat.v
// @brief      Testbench para el calculador de superficie s_bat.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_s_bat
// @brief     Verifica el cálculo de la superficie de deslizamiento de la batería.
//
// @details
// Valida el módulo s_bat comprobando la combinación de errores de tensión
// y corriente para el control STC. Se verifican casos de:
// 1. Errores nulos.
// 2. Error de corriente únicamente.
// 3. Error de tensión únicamente.
// 4. Errores combinados.
//
//======================================================================
`timescale 1ns / 1ps

module tb_s_bat;


  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  localparam Q20 = 1 << 20;
  
  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg signed [31:0] i_bat, i_bat_ref, v_sc_ref, v_sc;
  wire signed [31:0] s_bat_val;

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
  s_bat DUT (
    .i_bat(i_bat), .i_bat_ref(i_bat_ref), 
    .v_sc_ref(v_sc_ref), .v_sc(v_sc), 
    .s_bat(s_bat_val)
  );

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("=======================================================");
    $display(" Fase 1.7: Superficie de deslizamiento de la batería");
    $display("=======================================================");


    //------------------------------------------------------------------
    // Prueba 1: Errores nulos, s_bat debe ser cero
    //------------------------------------------------------------------
    i_bat = 0; i_bat_ref = 0; v_sc_ref = 0; v_sc = 0;
    #10;
    check("T1 (Ceros): s_bat == 0.0", s_bat_val == 32'sd0);
    
    //------------------------------------------------------------------
    // Prueba 2: Solo error de corriente
    //------------------------------------------------------------------
    i_bat = 5 * Q20; i_bat_ref = 1 * Q20; v_sc_ref = 0; v_sc = 0;
    #10;
    check("T2 (Error I): s_bat == 4.0", s_bat_val == 4 * Q20);
    
    //------------------------------------------------------------------
    // Prueba 3: Solo error de tensión
    //------------------------------------------------------------------
    i_bat = 0; i_bat_ref = 0; v_sc_ref = 12 * Q20; v_sc = 13 * Q20;
    #10;
    check("T3 (Error V): s_bat == 20.0", s_bat_val == 20 * Q20);
    
    //------------------------------------------------------------------
    // Prueba 4: Errores combinados
    //------------------------------------------------------------------
    i_bat = 1 * Q20; i_bat_ref = 3 * Q20; v_sc = 11 * Q20; v_sc_ref = 12 * Q20;
    #10;
    check("T4 (Mixto): s_bat == -22.0", s_bat_val == -22 * Q20);
    
    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_bat Surface: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end
endmodule
