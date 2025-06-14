`timescale 1ns / 1ps

module reverse_stream #(parameter N=8) (
		input [N-1:0] in,
		output [N-1:0] out
		);
		genvar i;
		generate
			for (i=0;i<N;i=i+1)
			begin : reverser
				assign out[i] = in[N-1-i];
			end
		endgenerate
		
endmodule