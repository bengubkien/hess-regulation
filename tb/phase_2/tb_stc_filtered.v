// Diagnostic closed-loop bench: actual filter, surface, STC and registered duty.
// Averaged synchronous boost plant (signed current), not a hardware validation.
`timescale 1ns/1ps
module tb_stc_filtered;
  reg clk = 0;
  always #2000 clk = ~clk;
  reg reset = 1;
  reg signed [31:0] raw = 0;
  wire signed [31:0] filtered, s;
  wire signed [20:0] u;
  wire [11:0] duty_next;
  reg [11:0] duty = 0;
  reg signed [31:0] lambda, alpha;
  iir_filter f(clk, reset, raw, filtered);
  s_current surface(filtered, 32'sd524288, s);
  stc controller(clk, reset, 1'b1, s, alpha, lambda, , u);
  duty_cycle_calculator dc(12'd0, u, duty_next);
  real current = 0.0, inductance, lam, alph;
  real total, squares, lo, hi, mean;
  integer k, n, adc;
  always @(posedge clk) begin
    if (reset) duty <= 0;
    else duty <= duty_next;
  end
  initial begin
    if (!$value$plusargs("lambda=%f", lam)) lam = 0.1;
    if (!$value$plusargs("alpha=%f", alph)) alph = 100.0;
    if (!$value$plusargs("L=%f", inductance)) inductance = 0.0002;
    lambda = $rtoi(lam * 4096.0 + 0.5);
    alpha = $rtoi(alph * 4096.0 + 0.5);
    repeat (4) @(negedge clk);
    reset = 0;
    total = 0; squares = 0; lo = 100; hi = -100; n = 0;
    for (k=0; k<50000; k=k+1) begin
      // Advance using the duty held over the preceding 4 us interval.
      current = current + (12.19 - (1.0-duty/4096.0)*18.28)*4e-6/inductance;
      // Actual SC ADC calibration and quantization; no reverse-current clamp.
      adc = $rtoi((19.06860256-current)/0.009017944 + 0.5);
      if (adc<0) adc=0;
      if (adc>4095) adc=4095;
      raw = 19994879 - 9456*adc;
      if (k>=25000) begin
        total=total+current; squares=squares+current*current; n=n+1;
        if (current<lo) lo=current;
        if (current>hi) hi=current;
      end
      @(negedge clk);
    end
    mean=total/n;
    $display("lambda=%f alpha=%f L=%f mean=%f std=%f pkpk=%f",lam,alph,inductance,mean,$sqrt(squares/n-mean*mean),hi-lo);
    if (mean < 0.48 || mean > 0.52) $fatal(1,"mean current out of range");
    if ($sqrt(squares/n-mean*mean) > 0.1) $fatal(1,"excess averaged-plant ripple");
    $finish;
  end
endmodule
