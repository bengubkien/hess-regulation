// Checks the supercapacitor sliding surface, s_sc, and how it combines the
// voltage and current errors. Note k_2 = 0.05, so the current error is the
// secondary term here, the other way round from s_bat.

`timescale 1ns / 1ps

module tb_s_sc;

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  localparam Q20 = 1 << 20;

  // k_2 from s_sc.v: 33'sh0CCCCCCCD read in En36 is 0.05.
  localparam K_2_NUM = 1;
  localparam K_2_DEN = 20;


  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg signed [31:0] v_bus, v_bus_ref, i_sc_ref, i_sc;
  wire signed [31:0] s_sc_val;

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
  s_sc DUT (
    .v_bus(v_bus), .v_bus_ref(v_bus_ref), 
    .i_sc_ref(i_sc_ref), .i_sc(i_sc), 
    .s_sc(s_sc_val)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("=======================================================");
    $display(" Phase 1.8: Supercapacitor sliding surface");
    $display("=======================================================");

    //------------------------------------------------------------------
    // Prueba 1: Errores nulos, s_sc debe ser cero
    //------------------------------------------------------------------
    v_bus = 0; v_bus_ref = 0; i_sc_ref = 0; i_sc = 0;
    #10;
    check("T1 (zeros): s_sc == 0.0", s_sc_val == 32'sd0);
    
    //------------------------------------------------------------------
    // Test 2: voltage error only
    //------------------------------------------------------------------
    v_bus = 25 * Q20; v_bus_ref = 24 * Q20; i_sc_ref = 0; i_sc = 0;
    #10;
    check("T2 (voltage error): s_sc == 1.0", s_sc_val == 1 * Q20);
    
    //------------------------------------------------------------------
    // Test 3: current error only
    //------------------------------------------------------------------
    // The current enters multiplied by k_2, which in s_sc.v is the constant
    // 33'sh0CCCCCCCD in En36, that is 0.05. With 10 A of error the surface is
    // 0.5, not 1.0.
    //
    // K_2_NUM/K_2_DEN rather than a hand-written 0.5, so retuning k_2 means
    // changing one number that sits next to the one it comes from.
    v_bus = 0; v_bus_ref = 0; i_sc_ref = 0; i_sc = 10 * Q20;
    #10;
    check("T3 (current error): s_sc == 10 A * k_2 == 0.5",
          s_sc_val == (10 * Q20 * K_2_NUM) / K_2_DEN);
    
    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_sc surface: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end
endmodule
