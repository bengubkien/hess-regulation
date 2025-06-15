`timescale 1ns/10ps

`include "filtro.v"
`include "conversion_corriente_sc.v"

module tb_filter_iir();

parameter c_CLOCK_PERIOD_NS = 5000;

reg loop_clk = 1'b0;
always #(c_CLOCK_PERIOD_NS/2)loop_clk = ~loop_clk;

   reg reset;
   reg signed [31:0]  x;
   wire signed [31:0]  y;

   real 	           i;
   real 	           aux1;
   
   // Instantiate the Unit Under Test (UUT)
   filtro DUT(
    .clk(loop_clk),
    .reset(reset),
    .filtro_in(x),
    .filtro_out(y)
   );

   initial 
     begin
   reset = 1'b1;   
	loop_clk = 0;
	x     = 32'd0;
	#40;
   @(posedge loop_clk);
   reset = 1;
	#40;
	reset = 0;
	#40;

    for (i=0;i<1000;i=i+1) begin  
       aux1 <= (16*$sin(2.0*3.1415926*i*1000.0/200000.0)+3*$sin(2.0*3.1415926*i*10000.0/200000.0))*(2**20);
       x    <= aux1;
       @(posedge loop_clk);
       if(i == 700)begin
         reset = 1;
       end
     end
   $stop;
     end
endmodule