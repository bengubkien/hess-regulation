`timescale 1 ns / 1 ns

module abs_sign
				(
				clk,
				signed_in,
				abs_out,
				sign_out
				);
		
	input clk;
	input signed [31:0] signed_in; // sfix32_En16
	output [15:0] abs_out; 	// uint16
	output sign_out; 	// boolean
		
	wire signed [47:0] scale_out_temp; // sfix48_En16
	wire signed [31:0] scale_out; // sfix32_En16
	wire signed [32:0] Abs_y;  // sfix33_En16
   wire [15:0] Abs_out1;  // uint16
   wire signed [31:0] Sign_out1;  // int32
   wire Compare_To_Zero_out1;
	reg signed [15:0] disp_gain = 16'sb0000_0000_0000_0000;
	
	always @(posedge clk)
	begin
		if (signed_in >= 32'sb0000_0000_0110_0100_0000_0000_0000_0000)
		begin
			disp_gain <= 16'sb0000_0000_0000_1010;
		end else
		begin
			disp_gain <= 16'sb0000_0000_0110_0100;
		end
	end
	
	assign scale_out_temp = disp_gain * signed_in; // 100
	assign scale_out = scale_out_temp[31:0];
	
	
	assign Abs_y = (scale_out < 32'sb00000000000000000000000000000000 ?  - ({scale_out[31], scale_out}) :
              {scale_out[31], scale_out});
   assign Abs_out1 = Abs_y[31:16];

   assign abs_out = Abs_out1;

   assign Sign_out1 = (scale_out > 32'sb00000000000000000000000000000000 ? 32'sb00000000000000000000000000000001 :
              (scale_out < 32'sb00000000000000000000000000000000 ? 32'sb11111111111111111111111111111111 :
              32'sb00000000000000000000000000000000));

   assign Compare_To_Zero_out1 = Sign_out1 >= 32'sb00000000000000000000000000000000;

   assign sign_out = Compare_To_Zero_out1;
	
endmodule