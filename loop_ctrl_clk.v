`timescale 1ns/1ps

module loop_ctrl_clk(
			input clk,
			output loop_clk
			);
			
			reg [7:0] counter = 8'd0;
			reg loop_clk_d = 1'b0;
		
	always @(posedge clk)
		begin
			counter = counter + 8'd1;
			
			if ( counter == 8'd100)
			begin
				loop_clk_d = !loop_clk_d;
				counter = 8'd0;
			end
				
		end
		
		assign loop_clk = loop_clk_d;
endmodule	
			