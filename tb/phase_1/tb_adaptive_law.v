// Checks the adaptive law: which way it adapts, its limits and its scale.
//
// The bench exists for three concrete faults in the HDL Coder version, and
// each has a test here so they cannot come back:
//
//   1. It compared signed s against the tube instead of |s|, so a surface far
//      out on the negative side drove the gain down instead of up. Covered by
//      the symmetry test.
//   2. The integrator increment truncated to zero, so lambda could never rise.
//   3. The constants arrived in model units, 2^W_SHIFT larger than the control
//      needs. Covered by instantiating both channels with their real
//      parameters and checking lambda_0 lands on the fixed gains.
//
// Both channels get the same stimulus, so any difference between them comes
// from the parameters and not from the input.

`timescale 1ns / 1ps

module tb_adaptive_law;

  localparam CLK_PERIOD = 4000;  // 4 us, the loop period

  localparam real Q20 = 1048576.0;
  localparam real Q12 = 4096.0;

  //--------------------------------------------------------------------
  // Constants for both channels
  //--------------------------------------------------------------------
  // From the simulation model (chart_45 and chart_37), divided by the
  // the channel's 2^W_SHIFT, and multiplied by Ts for the integrator step.
  // Converter 1 = supercapacitor  = thesis channel 2, W_SHIFT = 13.
  // Converter 2 = battery         = thesis channel 1, W_SHIFT = 18.
  localparam signed [47:0] SC_L0   = 48'sd2123366400;
  localparam signed [47:0] SC_LMIN = 48'sd849346560 ;
  localparam signed [47:0] SC_LMAX = 48'sd67947724800;
  localparam signed [47:0] SC_WSTP = 48'sd52429     ;
  localparam signed [47:0] SC_GSTP = 48'sd524       ;
  localparam signed [31:0] SC_EPS  = 32'sd2621      ;  // 0.0025
  localparam signed [31:0] SC_ZETA = 32'sd20        ;

  localparam signed [47:0] BT_L0   = 48'sd696320000 ;
  localparam signed [47:0] BT_LMIN = 48'sd69632000  ;
  localparam signed [47:0] BT_LMAX = 48'sd22282240000;
  localparam signed [47:0] BT_WSTP = 48'sd49152     ;
  localparam signed [47:0] BT_GSTP = 48'sd16        ;
  localparam signed [31:0] BT_EPS  = 32'sd104858    ;  // 0.1
  localparam signed [31:0] BT_ZETA = 32'sd10        ;

  // The fixed gains control_subsystem already uses in decoupled mode. Each
  // channel's lambda_0 must land exactly on these.
  localparam signed [31:0] SC_FIXED = 32'sd8100;  // 0x1FA4
  localparam signed [31:0] BT_FIXED = 32'sd2656;  // 0x0A60

  reg                clk        = 1'b0;
  reg                reset      = 1'b1;
  reg  signed [31:0] s          = 32'sd0;

  wire signed [31:0] lam_sc, alp_sc, lam_bt, alp_bt;

  adaptive_law #(
      .LAMBDA_0(SC_L0), .LAMBDA_MIN(SC_LMIN), .LAMBDA_MAX(SC_LMAX),
      .STEP_OMEGA(SC_WSTP), .STEP_GAMMA(SC_GSTP),
      .EPSILON(SC_EPS), .ZETA(SC_ZETA)
  ) DUT_SC (
      .clk(clk), .reset(reset), .s(s),
      .lambda(lam_sc), .alpha(alp_sc)
  );

  adaptive_law #(
      .LAMBDA_0(BT_L0), .LAMBDA_MIN(BT_LMIN), .LAMBDA_MAX(BT_LMAX),
      .STEP_OMEGA(BT_WSTP), .STEP_GAMMA(BT_GSTP),
      .EPSILON(BT_EPS), .ZETA(BT_ZETA)
  ) DUT_BT (
      .clk(clk), .reset(reset), .s(s),
      .lambda(lam_bt), .alpha(alp_bt)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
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

  function signed [31:0] to_en20; input real x; begin to_en20 = $rtoi(x * Q20); end endfunction

  // Hold s for n cycles and record how far each lambda moved.
  integer sc_before, sc_after, bt_before, bt_after;
  task hold;
    input real    value;
    input integer n;
    input [511:0] label;
    begin
      s = to_en20(value);
      @(negedge clk);
      sc_before = lam_sc; bt_before = lam_bt;
      repeat (n) @(negedge clk);
      sc_after = lam_sc; bt_after = lam_bt;
      $display("    %0s (s = %0.4f): conv1 %0d -> %0d (%0d)   conv2 %0d -> %0d (%0d)",
               label, value, sc_before, sc_after, sc_after - sc_before,
               bt_before, bt_after, bt_after - bt_before);
    end
  endtask

  initial begin
    $display("========================================");
    $display(" Adaptive gain law");
    $display("========================================");

    //------------------------------------------------------------------
    // 1. Startup, and the scale
    //------------------------------------------------------------------
    // Read while still in reset, before the law takes its first step.
    reset = 1'b1;
    repeat (2) @(negedge clk);

    $display("    in reset: conv1 lambda = %0d, conv2 lambda = %0d", lam_sc, lam_bt);
    check("conv 1 starts at the decoupled mode fixed gain",
          lam_sc == SC_FIXED);
    check("conv 2 starts at the decoupled mode fixed gain",
          lam_bt == BT_FIXED);
    check("conv 1: alpha is zeta times lambda", alp_sc == SC_ZETA * lam_sc);
    check("conv 2: alpha is zeta times lambda", alp_bt == BT_ZETA * lam_bt);

    reset = 1'b0;

    //------------------------------------------------------------------
    // 2. Outside the tube the gain rises, and it really moves
    //------------------------------------------------------------------
    hold(1.0, 200, "outside the tube, positive");
    check("conv 1: the gain moves", sc_after != sc_before);
    check("conv 2: the gain moves", bt_after != bt_before);
    check("conv 1: outside the tube it rises", sc_after > sc_before);
    check("conv 2: outside the tube it rises", bt_after > bt_before);

    //------------------------------------------------------------------
    // 3. Inside the tube it falls
    //------------------------------------------------------------------
    hold(0.0, 200, "inside the tube     ");
    check("conv 1: inside the tube it falls", sc_after < sc_before);
    check("conv 2: inside the tube it falls", bt_after < bt_before);

    //------------------------------------------------------------------
    // 4. Symmetry: the test this bench was written for
    //------------------------------------------------------------------
    // s = -1 is as far off the sliding surface as s = +1. Compared with
    // signed s instead of |s|, this case drove the gain down.
    hold(-1.0, 200, "outside the tube, NEGATIVE");
    check("conv 1: it rises on the negative side too", sc_after > sc_before);
    check("conv 2: it rises on the negative side too", bt_after > bt_before);

    //------------------------------------------------------------------
    // 5. The tube is where it says it is
    //------------------------------------------------------------------
    // The two channels have very different tubes, 0.0025 and 0.1. At s = 0.01
    // converter 1 is outside and converter 2 inside, so their gains
    // they must move in opposite directions. That is what distinguishes each
    // channel using its own epsilon from both sharing one.
    hold(0.01, 200, "between the two tubes");
    check("conv 1 (tube 0.0025) sees 0.01 as outside and rises", sc_after > sc_before);
    check("conv 2 (tube 0.1) sees 0.01 as inside and falls",   bt_after < bt_before);

    //------------------------------------------------------------------
    // 6. Piso
    //------------------------------------------------------------------
    // Below the floor the law pushes up with gamma, so the
    // gain cannot fall to zero and switch the control off by itself.
    $display("    (letting the gains fall to the floor)");
    s = to_en20(0.0);
    repeat (400000) @(negedge clk);
    $display("    after the fall: conv1 = %0d (floor %0d), conv2 = %0d (floor %0d)",
             lam_sc, SC_LMIN >>> 18, lam_bt, BT_LMIN >>> 18);
    // One LSB below is tolerated, and that is not a concession: the law
    // enters the gamma branch when lambda <= lambda_min, so lambda has to dip
    // below the floor to activate it. The step it crosses with is worth 0.2 of
    // an output LSB in En30, but truncating to En12 shows it as a whole LSB.
    // That is 0.0002 on a floor of 0.79. Demanding exact equality would demand
    // that the law never enter the branch that holds it up.
    check("conv 1 falls no more than one LSB below the floor",
          lam_sc >= (SC_LMIN >>> 18) - 1);
    check("conv 2 falls no more than one LSB below the floor",
          lam_bt >= (BT_LMIN >>> 18) - 1);
    check("and it stays there, it does not keep falling",
          lam_sc <= (SC_LMIN >>> 18) + 1 && lam_bt <= (BT_LMIN >>> 18) + 1);

    //------------------------------------------------------------------
    // 7. Techo
    //------------------------------------------------------------------
    // Not in the thesis. It exists because a surface stuck outside the tube
    // (a broken measurement, an impossible reference) would grow lambda
    // without bound, and a huge gain saturates the duty cycle
    // forma permanente.
    $display("    (pushing the gains against the ceiling)");
    s = to_en20(1.0);
    repeat (2000000) @(negedge clk);
    $display("    after the rise: conv1 = %0d (ceiling %0d), conv2 = %0d (ceiling %0d)",
             lam_sc, SC_LMAX >>> 18, lam_bt, BT_LMAX >>> 18);
    check("conv 1 does not exceed the ceiling", lam_sc <= (SC_LMAX >>> 18));
    check("conv 2 does not exceed the ceiling", lam_bt <= (BT_LMAX >>> 18));
    check("conv 1 actually reached the ceiling", lam_sc == (SC_LMAX >>> 18));
    check("alpha follows lambda at the ceiling", alp_sc == SC_ZETA * lam_sc);

    //------------------------------------------------------------------
    // 8. Reset returns the law to its starting point
    //------------------------------------------------------------------
    // The subsystem holds the law in reset while it is off, so
    // that switching it on always starts from lambda_0 and not from wherever
    // vez anterior.
    reset = 1'b1;
    @(negedge clk);
    check("reset returns conv 1 to lambda_0", lam_sc == SC_FIXED);
    check("reset returns conv 2 to lambda_0", lam_bt == BT_FIXED);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" ADAPTIVE LAW: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FAILED ***", fail_count);
    else $display(" ALL TESTS PASSED");
    $display("========================================");
    $finish;
  end

endmodule
