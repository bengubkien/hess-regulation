// Checks the battery sliding surface, s_bat, and how it combines the voltage
// and current errors:
//
//   1. Both errors together.
//   2. Current error only.
//   3. Voltage error only.

`timescale 1ns / 1ps

module tb_s_bat;


  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  localparam Q20 = 1 << 20;
  
  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg signed [31:0] i_bat, i_bat_ref, v_sc_ref, v_sc;
  wire signed [31:0] s_bat_val;

  //--------------------------------------------------------------------
  // Test harness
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
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask
  
  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  s_bat DUT (
    .i_bat(i_bat), .i_bat_ref(i_bat_ref), 
    .v_sc_ref(v_sc_ref), .v_sc(v_sc), 
    .s_bat(s_bat_val)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("=======================================================");
    $display(" Phase 1.7: Battery sliding surface");
    $display("=======================================================");


    //------------------------------------------------------------------
    // Prueba 1: Errores nulos, s_bat debe ser cero
    //------------------------------------------------------------------
    i_bat = 0; i_bat_ref = 0; v_sc_ref = 0; v_sc = 0;
    #10;
    check("T1 (zeros): s_bat == 0.0", s_bat_val == 32'sd0);
    
    //------------------------------------------------------------------
    // Test 2: current error only
    //------------------------------------------------------------------
    i_bat = 5 * Q20; i_bat_ref = 1 * Q20; v_sc_ref = 0; v_sc = 0;
    #10;
    check("T2 (current error): s_bat == 4.0", s_bat_val == 4 * Q20);
    
    //------------------------------------------------------------------
    // Test 3: voltage error only
    //------------------------------------------------------------------
    i_bat = 0; i_bat_ref = 0; v_sc_ref = 12 * Q20; v_sc = 13 * Q20;
    #10;
    check("T3 (voltage error): s_bat == 20.0", s_bat_val == 20 * Q20);
    
    //------------------------------------------------------------------
    // Prueba 4: Errores combinados
    //------------------------------------------------------------------
    i_bat = 1 * Q20; i_bat_ref = 3 * Q20; v_sc = 11 * Q20; v_sc_ref = 12 * Q20;
    #10;
    check("T4 (both): s_bat == -22.0", s_bat_val == -22 * Q20);
    
    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_bat surface: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end
endmodule
