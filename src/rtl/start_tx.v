`timescale 1ns/1ps

module start_tx #(parameter CR=2_500_000) (
					input clk,
					input rst,
					output [9:0] microsec,
					output [9:0] milis,
					output init_wr
					);
					
					reg [25:0] count = 0;
					reg init_wr_r;
					reg [9:0] microsec_r=10'd996;
					reg [9:0] milis_r=10'd999;

	always @(posedge clk) begin
		
		if (rst)
		begin
			init_wr_r = 1'b0;
			count = 0;
		end else begin
			
			init_wr_r = (count == 0) ? 1'b1 : 1'b0;
						
			count = count + 26'd1;
			if ( count == CR )
			begin
				count = 0;
			end
		end
	end
	
	always @(posedge clk) begin

			microsec_r = microsec_r + 10'd4;
			if (microsec_r == 1000)
			begin	
				microsec_r = 0;
				milis_r = milis_r + 10'd1;
				if (milis_r == 1000)
				begin	
					milis_r = 0;
				end
			end
			
    end

	assign init_wr = init_wr_r;
	assign microsec = microsec_r;
	assign milis = milis_r;
	 
endmodule

//	 always @(posedge MAX10_CLK1_50) begin
//		
//		init_wr = (count <= 2_500_000 && count >= 2_499_999 ) ? 1'b1 : 1'b0;
//		//wr_stream = {ch4_filt[7:0],4'b0000,ch4_filt[11:8],ch3_filt[7:0],4'b0000,ch3_filt[11:8],ch2_filt[7:0],4'b0000,ch2_filt[11:8],ch1_filt[7:0],4'b0000,ch1_filt[11:8],in5[3:0],in4[3:0],in3[3:0],in2[3:0],in1[3:0],in0[3:0],milis[7:0],6'b000000,milis[9:8]};
//					
//			// # 13	| micro segs (2 bytes)  | milisegs (2 bytes) |  segs (1 byte)	|  min (1 byte)	|  hora (1 byte)	|  canal 1 (2 bytes)	  |  canal 2 (2 bytes)	 |  canal 3 (2 bytes)	|
//		//wr_stream = {6'b000000,microsec[9:0],6'b000000,milis[9:0],in1[3:0],in0[3:0],in3[3:0],in2[3:0],in5[3:0],in4[3:0],4'b0000,ch1_filt[11:0],4'b0000,ch2_filt[11:0],4'b0000,ch3_filt[11:0]};//,
//			//	# 13  | micro segs (2 bytes)  | milisegs (2 bytes) |  segs (1 byte)	|  min (1 byte)	|  hora (1 byte)	|  canal 1 (2 bytes)	  |  canal 2 (2 bytes)	 |  canal 3 (2 bytes)	|  canal 4 (2 bytes)	  |  D1 (2 bytes)  |  D2 (2 bytes)  |  Ref IL1 (2 bytes)  |  Ref IL2 (2 bytes)  |
//			// # 10	  |  canal 4 (2 bytes)	  |  D1 (2 bytes)  |  D2 (2 bytes)  |  Ref IL1 (2 bytes)  |  Ref IL2 (2 bytes)  |
//		//wr_stream_b = {4'b0000,ch4_filt[11:0],4'b0000,d1[11:0],4'b0000,d2[11:0],I1_ref_input_pi[19:4],I2_ref_input_pi[19:4]};
//			// # 10	  |  canal 4 (2 bytes)	  |  D1 (2 bytes)  |  D2 (2 bytes)  |  Ref IL1 (2 bytes)  |  Ref IL2 (2 bytes)  |
//						
//		count = count + 26'd1;
//		if ( count == 2_500_000 )
//		begin
//			count = 0;
//		end
//
//		usec = usec + 6'd1;
//		if (usec == 50)
//		begin
//			usec = 0;
//
//			microsec = microsec + 10'd1;
//			if (microsec == 1000)
//			begin	
//				microsec = 0;
//				milis = milis + 10'd1;
//				if (milis == 1000)
//				begin	
//					milis = 0;
//				end
//			end
//		end
//		
////		milsec = milsec + 16'd1;
////		if (milsec == 50_000)
////		begin
////			milsec = 0;
////			milis = milis + 10'd1;
////			if (milis == 1000)
////			begin	
////				milis = 0;
////			end
////		end
//		
//    end