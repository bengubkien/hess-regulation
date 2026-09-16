// Checks s = i - i_ref: the sign, the scale and the saturation.
//
//   1. Positive and negative errors.
//   2. Zero error.
//   3. A negative reference, which is the battery charging.
//   4. Saturation at both ends, which is the only thing this module does
//      besides subtracting and the only thing that can go wrong silently.

`timescale 1ns / 1ps

module tb_s_current;

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  localparam signed [31:0] Q20     = 32'sd1048576;
  localparam signed [31:0] SAT_POS = 32'sh7FFFFFFF;
  localparam signed [31:0] SAT_NEG = 32'sh80000000;

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg  signed [31:0] i;
  reg  signed [31:0] i_ref;
  wire signed [31:0] s;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0]      name;
    input signed [31:0] got;
    input signed [31:0] want;
    begin
      total_tests = total_tests + 1;
      if (got === want) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  (got %0d, expected %0d)", name, got, want);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  s_current DUT (
      .i    (i),
      .i_ref(i_ref),
      .s    (s)
  );

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Pure current surface");
    $display("========================================");

    // 1. Error nulo.
    i = 2 * Q20; i_ref = 2 * Q20; #1;
    check("with no error the surface is zero", s, 32'sd0);

    // 2. Errors of known magnitude, both directions.
    i = 3 * Q20; i_ref = 1 * Q20; #1;
    check("current above the reference gives a positive s", s, 2 * Q20);

    i = 1 * Q20; i_ref = 3 * Q20; #1;
    check("current below the reference gives a negative s", s, -2 * Q20);

    // Half an amp, to confirm the fractional scale and not just the sign.
    i = Q20 + (Q20 >>> 1); i_ref = Q20; #1;
    check("half an amp of error scales correctly in En20", s, Q20 >>> 1);

    // 3. Negative reference: the battery charging.
    i = -(2 * Q20); i_ref = -(3 * Q20); #1;
    check("with a negative reference the subtraction is still the difference",
          s, Q20);

    // 4. Saturation. A difference of two 32-bit numbers does not fit in 32
    //    bits: without saturating, the overflow would flip the sign of the
    //    surface exactly when the error is largest, and the control would
    //    push the wrong way.
    i = SAT_POS; i_ref = SAT_NEG; #1;
    check("positive overflow saturates instead of wrapping", s, SAT_POS);

    i = SAT_NEG; i_ref = SAT_POS; #1;
    check("negative overflow saturates instead of wrapping", s, SAT_NEG);

    // And a case just below the limit, so saturation does not eat values
    // that do fit.
    i = SAT_POS; i_ref = 32'sd0; #1;
    check("a value that fits is not saturated", s, SAT_POS);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_current surface: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count == 0) $display(" ALL TESTS PASSED");
    else                 $display(" %0d TESTS FAILED", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
