`timescale 1ns/1ps
// Exercise the bundled bus crossing at changing source/destination phases.
module tb_pwm_subsystem;
  reg pwm_clk=0, duty_clk=0, reset_n=0;
  reg en1=0, en2=0;
  reg [11:0] next1=0, next2=0, d1=0, d2=0;
  wire a1,a2,l1,h1,l2,h2;
  always #6.101695 pwm_clk=~pwm_clk;
  always #2000 duty_clk=~duty_clk;
  // Match control_subsystem's registered outputs, including simultaneous NBA.
  always @(posedge duty_clk) begin d1<=next1; d2<=next2; end
  pwm_subsystem dut(.duty_clk(duty_clk),.reset_n(reset_n),.pwm_clk(pwm_clk),
    .duty_cycle_1(d1),.duty_cycle_2(d2),.pwm_1_enable(en1),.pwm_2_enable(en2),
    .pwm_1_active_led(a1),.pwm_2_active_led(a2),
    .pwm_1_low(l1),.pwm_1_high(h1),.pwm_2_low(l2),.pwm_2_high(h2));
  integer k;
  initial begin
    repeat(3) @(negedge duty_clk);
    reset_n=1;
    en1=1; en2=1;
    for(k=0;k<300;k=k+1) begin
      next1 = (k%2) ? 12'h7ff : 12'h800;
      next2 = (k%2) ? 12'h111 : 12'he66;
      @(posedge duty_clk); #80;
      if(dut.duty_received !== {d2,d1}) $fatal(1,"duty word lost or torn");
      @(negedge duty_clk);
    end
    // Independent disable and system reset must not wait for a carrier wrap.
    #1 en1=0; #1;
    if(l1 || h1 || !a2) $fatal(1,"independent enable failed");
    reset_n=0; #1;
    if(l1 || h1 || l2 || h2) $fatal(1,"reset did not disable gates");
    repeat(3) @(negedge duty_clk);
    reset_n=1; en1=1;
    @(posedge duty_clk); #80;
    if(dut.duty_received !== {d2,d1}) $fatal(1,"CDC did not recover after reset");
    $display("PASS: 300 coherent duty pairs, independent disable, reset/restart");
    $finish;
  end
endmodule
