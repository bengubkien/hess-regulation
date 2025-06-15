`timescale 1ns/10ps

`include "PWM.v"


module tb_PWM();

parameter c_CLOCK_PERIOD_NS = 1000;

reg pwm_clk = 1'b0;
always #(c_CLOCK_PERIOD_NS/2)pwm_clk = ~pwm_clk;
   reg [11:0]  D;
   reg SW;

   wire PWMA;
   wire PWMB;
   wire led;

   real 	           i;
   real 	           aux1;
   
   // Instantiate the Unit Under Test (UUT)
   PWM DUT(
    .clk(pwm_clk),
    .SW(SW),
    .D(D),
    .on(led),
    .PWMA(PWMA),
    .PWMB(PWMB)
   );

   initial 
     begin
   SW = 1'b0;
	pwm_clk = 0;
	D     = 12'd0;
	#400000;
   SW = 1'b0;
   #400000;
   SW = 1'b1;
   @(posedge pwm_clk);
   D = 12'b0011_1111_1111;
	#50000000;
   SW = 1'b0;
   #50000000;
   SW = 1'b1;
   #50000000;
   $stop;
     end
endmodule