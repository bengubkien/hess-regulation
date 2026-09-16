// Checks the divider: quotient, sign, rounding toward zero and saturation.
//
// Fixed vectors first, then a random sweep against a reference computed in the
// testbench.
//
// Division truncates toward zero, which is what restoring division on
// magnitudes does: it divides the absolute values and applies the sign
// afterwards.

`timescale 1ns / 1ps

module tb_divider;

  localparam integer WIDTH = 32;
  localparam integer FRAC  = 20;
  localparam signed [63:0] ONE = 64'sd1048576;  // 1.0 in En20

  reg  signed [WIDTH-1:0] num;
  reg  signed [WIDTH-1:0] den;
  wire signed [WIDTH-1:0] quot;

  divider #(.WIDTH(WIDTH), .FRAC(FRAC)) DUT (
      .num (num ),
      .den (den ),
      .quot(quot)
  );

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0]           name;
    input signed [WIDTH-1:0] got;
    input signed [63:0]      want;
    begin
      total_tests = total_tests + 1;
      if ($signed(got) === want[WIDTH-1:0]) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  (got %0d, expected %0d)", name, got, want);
      end
    end
  endtask

  // Reference quotient: truncated toward zero, like the DUT.
  function signed [63:0] expected;
    input signed [63:0] n;
    input signed [63:0] d;
    reg signed [63:0] nm, dm, q;
    reg               neg;
    begin
      if (d == 64'sd0) begin
        expected = 64'sd0;  // unused: the bench does not test den = 0
      end else begin
        neg = (n < 0) ^ (d < 0);
        nm  = (n < 0) ? -n : n;
        dm  = (d < 0) ? -d : d;
        q   = (nm <<< FRAC) / dm;
        if (q > 64'sd2147483647) q = 64'sd2147483647;  // saturacion
        expected = neg ? -q : q;
      end
    end
  endfunction

  integer k;
  reg signed [63:0] n64, d64, exp64;

  initial begin
    $display("========================================");
    $display(" Fixed-point divider");
    $display("========================================");

    // --- Casos dirigidos -------------------------------------------
    num = 4 * ONE;  den = 2 * ONE;  #1;
    check("4 / 2 = 2", quot, 2 * ONE);

    num = 1 * ONE;  den = 4 * ONE;  #1;
    check("1 / 4 = 0.25", quot, ONE / 4);

    num = -(6 * ONE); den = 3 * ONE; #1;
    check("-6 / 3 = -2", quot, -(2 * ONE));

    num = 6 * ONE;  den = -(3 * ONE); #1;
    check("6 / -3 = -2", quot, -(2 * ONE));

    num = -(6 * ONE); den = -(3 * ONE); #1;
    check("-6 / -3 = 2 (the signs cancel)", quot, 2 * ONE);

    num = 0;  den = 5 * ONE;  #1;
    check("0 / 5 = 0", quot, 64'sd0);

    // The decoupling case: L*w/v_bus with real numbers.
    // 200e-6 * 240000 = 48.0 ; 48 / 48 = 1.0
    num = 48 * ONE; den = 48 * ONE; #1;
    check("48 / 48 = 1 (the channel 1 operating point)", quot, ONE);

    // --- Saturation ---------------------------------------------------
    // Tiny denominator: the quotient does not fit in 32 bits and saturates.
    num = 1000 * ONE; den = 1; #1;
    check("a tiny denominator saturates instead of wrapping",
          quot, 64'sd2147483647);

    num = -(1000 * ONE); den = 1; #1;
    check("and saturates with the right sign", quot, -64'sd2147483647);

    // --- Barrido aleatorio ------------------------------------------
    for (k = 0; k < 3000; k = k + 1) begin
      n64 = $signed({$random} % 32'sd200000000) - 64'sd100000000;
      d64 = $signed({$random} % 32'sd20000000)  - 64'sd10000000;
      if (d64 == 0) d64 = 64'sd1048576;   // the bench does not test den = 0
      num = n64[WIDTH-1:0];
      den = d64[WIDTH-1:0];
      #1;
      // Verilog-2005 does not allow bit-selecting a function result, so the
      // expected value goes through a variable.
      exp64 = expected($signed(num), $signed(den));
      total_tests = total_tests + 1;
      if ($signed(quot) === exp64[WIDTH-1:0]) begin
        pass_count = pass_count + 1;
      end else begin
        fail_count = fail_count + 1;
        if (fail_count < 10)
          $display("[FAIL] sweep k=%0d: %0d / %0d = %0d, expected %0d",
                   k, num, den, quot, exp64);
      end
    end
    $display("[INFO] random sweep of 3000 cases finished");

    //------------------------------------------------------------------
    $display("========================================");
    $display(" Divider: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count == 0) $display(" ALL TESTS PASSED");
    else                 $display(" %0d TESTS FAILED", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
