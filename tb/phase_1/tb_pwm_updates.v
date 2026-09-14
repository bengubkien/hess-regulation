`timescale 1ns/1ps
// Duty changes must never commute the bridge in the middle of a carrier cycle.
module tb_pwm_updates;
  reg clk=0, enable=0;
  reg [11:0] duty=2048;
  wire active, low_gate, high_gate;
  always #6 clk=~clk;
  pwm_generator dut(clk,enable,duty,active,low_gate,high_gate);
  integer k;
  reg was_low, was_high;
  task check_static;
    input [11:0] value;
    integer j, lows, highs, expected_highs;
    begin
      @(negedge clk); duty=value;
      repeat(8192) @(negedge clk);
      lows=0; highs=0;
      for(j=0;j<4096;j=j+1) begin
        @(posedge clk); #1;
        lows=lows+low_gate; highs=highs+high_gate;
      end
      expected_highs = (value<4094) ? 4094-value : 0;
      if(lows!=value || highs!=expected_highs)
        $fatal(1,"wrong pulse widths: D=%d low=%d high=%d",value,lows,highs);
    end
  endtask
  initial begin
    repeat(4) @(negedge clk);
    enable=1;
    repeat(5000) @(negedge clk);
    // At count ~904, reducing duty past the counter used to swap both gates.
    if (!low_gate || high_gate) $fatal(1,"test must start in low-side pulse");
    #2 duty=512;
    #1;
    if (!low_gate || high_gate)
      $fatal(1,"live duty changed gate outputs between PWM clock edges");
    for(k=0;k<20000;k=k+1) begin
      was_low=low_gate; was_high=high_gate;
      @(posedge clk); #1;
      if (low_gate && high_gate) $fatal(1,"overlapping gate outputs");
      if ((was_low && high_gate) || (was_high && low_gate))
        $fatal(1,"complementary turn-on without a full dead-time tick");
      @(negedge clk);
      // Large, frequent changes stress both sides of the carrier threshold.
      if(k%137==0) duty = (duty<2048) ? 3686 : 409;
    end
    check_static(0);
    check_static(1);
    check_static(2048);
    check_static(4094);
    check_static(4095);
    #2 enable=0;
    #1;
    if(low_gate || high_gate) $fatal(1,"disable must turn off both gates immediately");
    $display("PASS: atomic PWM updates, registered gates, dead time, immediate disable");
    $finish;
  end
endmodule
