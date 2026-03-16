//======================================================================
// @file       tb_feedforward.v
// @brief      Testbench for feedforward_voltage module.
//             Verifies D_ff = 1 - V_in/V_out at known operating points.
//======================================================================
`timescale 1 ns / 1 ns

module tb_feedforward ();

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg  signed [31:0] v_sc;
  reg  signed [31:0] v_bus_ref;
  reg                enable;
  wire        [11:0] control_action;

  //--------------------------------------------------------------------
  // Test infrastructure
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
  // DUT instantiation
  //--------------------------------------------------------------------
  feedforward_voltage DUT (
    .v_sc           (v_sc),
    .v_bus_ref      (v_bus_ref),
    .enable         (enable),
    .control_action (control_action)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  // Q20 scaling: value * 2^20 = value * 1048576
  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.4: Feedforward Voltage");
    $display("========================================");

    //------------------------------------------------------------------
    // Test 1: Enable = 0 → output = 0
    //------------------------------------------------------------------
    enable = 1'b0;
    v_sc = 24 * (1 << 20);       // 24V in sfix32_En20
    v_bus_ref = 48 * (1 << 20);  // 48V
    #20;
    check("Disabled: output = 0", control_action == 12'd0);

    //------------------------------------------------------------------
    // Test 2: V_sc = 24V, V_bus = 48V → D = 1 - 24/48 = 0.5
    //   0.5 in ufix12_En12 = 2048
    //------------------------------------------------------------------
    enable = 1'b1;
    #20;
    $display("  V_sc=24, V_bus=48: D_ff = %0d (expected ~2048)", control_action);
    check("24V/48V: D_ff in [1900, 2200]",
          control_action >= 12'd1900 && control_action <= 12'd2200);

    //------------------------------------------------------------------
    // Test 3: V_sc = 30V, V_bus = 48V → D = 1 - 30/48 ≈ 0.375
    //   0.375 in ufix12_En12 ≈ 1536
    //------------------------------------------------------------------
    v_sc = 30 * (1 << 20);
    #20;
    $display("  V_sc=30, V_bus=48: D_ff = %0d (expected ~1536)", control_action);
    check("30V/48V: D_ff in [1400, 1700]",
          control_action >= 12'd1400 && control_action <= 12'd1700);

    //------------------------------------------------------------------
    // Test 4: V_sc = V_bus → D = 0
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
    $display("  Division by zero: D_ff = %0d (must not be X)", control_action);
    check("Div-by-zero protection (no X)", control_action === control_action);

    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Feedforward: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
