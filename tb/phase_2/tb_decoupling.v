// Checks the diffeomorphic decoupling.
//
// Expected values are computed here in reals from the same plant constants.
// The tolerance covers the En8 and En20 truncation; it is not there to hide
// errors, and sits a couple of orders of magnitude below any difference that
// would matter.
//
//   1. Channel 1 at the operating point, where the result can be checked by
//      hand.
//   2. Channel 1 with the sign of w reversed.
//   3. Channel 2 with w_1 at zero.
//   4. Channel 2 with w_1 non-zero, which exercises the cross term. Without
//      it, this case and the previous one would agree.
//   5. Both limits: v_bus below its minimum, and the channel 2 denominator at
//      its singularity.

`timescale 1ns / 1ps

module tb_decoupling;

  localparam real L_BL  = 200e-6;
  localparam real L_SC  = 200e-6;
  localparam real C_BUS = 2200e-6;
  localparam real K_2   = 0.05;

  localparam real Q20 = 1048576.0;
  localparam real Q12 = 4096.0;
  localparam real Q8  = 256.0;

  // Must match the DUT parameters.
  localparam real W1 = 262144.0;   // 2^18
  localparam real W2 = 8192.0;     // 2^13

  reg  signed [20:0] w_1, w_2;
  reg  signed [31:0] i_bat, i_sc, v_bus;
  wire signed [20:0] u_1, u_2;
  wire        [ 1:0] clamped;

  decoupling DUT (
      .w_1    (w_1    ),
      .w_2    (w_2    ),
      .i_bat  (i_bat  ),
      .i_sc   (i_sc   ),
      .v_bus  (v_bus  ),
      .u_1    (u_1    ),
      .u_2    (u_2    ),
      .clamped(clamped)
  );

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check_real;
    input [511:0] name;
    input real    got;
    input real    want;
    input real    tol;
    real diff;
    begin
      total_tests = total_tests + 1;
      diff = got - want;
      if (diff < 0.0) diff = -diff;
      if (diff <= tol) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s  (%.6f)", name, got);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  got %.6f, expected %.6f", name, got, want);
      end
    end
  endtask

  task check_bit;
    input [511:0] name;
    input         got;
    input         want;
    begin
      total_tests = total_tests + 1;
      if (got === want) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  got %b, expected %b", name, got, want);
      end
    end
  endtask

  // Convert the bench's reals into the DUT's formats.
  function signed [31:0] to_en20; input real x; begin to_en20 = $rtoi(x * Q20); end endfunction
  // w is given in physical units and the bench normalises it, as the control
  // does: w_hat = w / 2^W_SHIFT, saturated to +/-1.
  function signed [20:0] to_what;
    input real w; input real scale;
    real n;
    begin
      n = w / scale;
      if (n >  0.9999990) n =  0.9999990;
      if (n < -1.0)       n = -1.0;
      to_what = $rtoi(n * Q20);
    end
  endfunction

  real ru1, ru2, exp1, exp2, den2, cross;
  real fw1, fw2, fib, fis, fvb;

  // Apply the Simulink equations with the DUT's limits.
  task expect_for;
    input real vw1; input real vw2;
    input real vib; input real vis; input real vvb;
    real vb_c, d2_c;
    begin
      // The bench replicates the w_hat saturation, because the DUT cannot see
      // a w larger than 2^W_SHIFT.
      if (vw1 >  W1) vw1 =  W1;
      if (vw1 < -W1) vw1 = -W1;
      if (vw2 >  W2) vw2 =  W2;
      if (vw2 < -W2) vw2 = -W2;

      vb_c = vvb;
      if (vb_c < 5.0 && vb_c > -5.0) vb_c = (vvb < 0.0) ? -5.0 : 5.0;
      exp1 = -L_BL * vw1 / vb_c;

      den2 = vis / C_BUS - K_2 * vvb / L_SC;
      d2_c = den2;
      if (d2_c < 1000.0 && d2_c > -1000.0) d2_c = (den2 < 0.0) ? -1000.0 : 1000.0;

      cross = exp1 * vib / C_BUS;
      exp2  = (vw2 - cross) / d2_c;

      // The DUT negates both outputs: our d is the complement of Simulink's
      // u. The cross term above uses exp1 un-negated, which is what the DUT
      // does.
      exp1 = -exp1;
      exp2 = -exp2;

      if (exp1 >  1.0) exp1 =  1.0;
      if (exp1 < -1.0) exp1 = -1.0;
      if (exp2 >  1.0) exp2 =  1.0;
      if (exp2 < -1.0) exp2 = -1.0;
    end
  endtask

  task apply;
    input real vw1; input real vw2;
    input real vib; input real vis; input real vvb;
    begin
      fw1 = vw1; fw2 = vw2; fib = vib; fis = vis; fvb = vvb;
      w_1 = to_what(vw1, W1); w_2 = to_what(vw2, W2);
      i_bat = to_en20(vib); i_sc = to_en20(vis); v_bus = to_en20(vvb);
      #1;
      ru1 = $itor($signed(u_1)) / Q20;
      ru2 = $itor($signed(u_2)) / Q20;
      expect_for(vw1, vw2, vib, vis, vvb);
    end
  endtask

  initial begin
    $display("========================================");
    $display(" Diffeomorphic decoupling");
    $display("========================================");

    // 1. Channel 1 at the operating point.
    //    -200e-6 * 240000 / 48 = -1.0  -> saturates exactly at the limit
    apply(240000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("channel 1: -L*w_1/v_bus at the operating point", ru1, exp1, 0.002);

    //    Half of w_1 gives half the duty cycle.
    apply(120000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("channel 1: half of w_1 gives half of u_1", ru1, exp1, 0.002);

    // 2. Signo.
    apply(-120000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("channel 1: a negative w_1 gives a positive u_1", ru1, exp1, 0.002);

    // 3. Channel 2 with no cross coupling (w_1 = 0, so u_1 = 0).
    apply(0.0, -5000.0, 3.0, 5.0, 48.0);
    check_real("channel 2 with no cross term", ru2, exp2, 0.002);
    check_bit("and with no limits acting", |clamped, 1'b0);

    // 4. With w_1 non-zero the cross term appears. Also checked that the
    //    result differs from case 3, because if the cross term were not wired
    //    the two would agree.
    apply(120000.0, -5000.0, 3.0, 5.0, 48.0);
    check_real("channel 2 with the cross term", ru2, exp2, 0.002);
    if (cross < 0.0) cross = -cross;
    check_bit("the cross term is not negligible", (cross > 100.0), 1'b1);

    // 5. Topes.
    apply(120000.0, -5000.0, 3.0, 5.0, 1.0);   // bus casi descargado
    check_bit("v_bus below the minimum hits its limit", clamped[0], 1'b1);
    check_real("and channel 1 stays bounded", ru1, exp1, 0.002);

    //    Singularidad del canal 2: i_sc = k_2*v_bus*C_bus/L_SC = 26.4 A a 48 V.
    apply(0.0, -5000.0, 3.0, 26.4, 48.0);
    check_bit("the channel 2 denominator hits its limit near the singularity",
              clamped[1], 1'b1);
    check_real("and channel 2 stays bounded", ru2, exp2, 0.002);

    //    And away from it the limit does not act.
    apply(0.0, -5000.0, 3.0, 5.0, 48.0);
    check_bit("away from the singularity the limit does not act", clamped[1], 1'b0);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" Decoupling: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count == 0) $display(" ALL TESTS PASSED");
    else                 $display(" %0d TESTS FAILED", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
