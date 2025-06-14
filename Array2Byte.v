`timescale 1ns / 1ps

module Array2Byte #(parameter N=23) (
		input clk,
		input init_tx,
		input tx_Active,
		input tx_Done,
		input [7:0] b1,b2,b3,b4,b5,b6,b7,b8,b9,b10,b11,b12,b13,b14,b15,b16,b17,b18,b19,b20,b21,b22,b23,
		output reg wr,
		output [7:0] wr_data
		);

		// Instanciación
//Array2Byte #(.N(23)) A2B(
//		.clk(MAX10_CLK1_50),
//		.init_tx(init_tx),
//		.tx_Active(tx_Active),
//		.tx_Done(tx_done),
//		.b1(wr_array[0]),
//		.b2(wr_array[1]),
//		.b3(wr_array[2]),
//		.b4(wr_array[3]),
//		.b5(wr_array[4]),
//		.b6(wr_array[5]),
//		.b7(wr_array[6]),
//		.b8(wr_array[7]),
//		.b9(wr_array[8]),
//		.b10(wr_array[9]),
//		.b11(wr_array[10]),
//		.b12(wr_array[11]),
//		.b13(wr_array[12]),
//		.b14(wr_array[13]),
//		.b15(wr_array[14]),
//		.b16(wr_array[15]),
//		.b17(wr_array[16]),
//		.b18(wr_array[17]),
//		.b19(wr_array[18]),
//		.b20(wr_array[19]),
//		.b21(wr_array[20]),
//		.b22(wr_array[21]),
//		.b23(wr_array[22]),
//		.wr(wr),
//		.wr_data(wr_data)
//		);	

// EJEMPLO ASIGNACIÓN
//		wr_array[0] <= {6'b000000,microsec[9:8]};
//		wr_array[1] <= microsec[7:0];
//		wr_array[2] <= {6'b000000,milis[9:8]};
//		wr_array[3] <= milis[7:0];
//		wr_array[4] <= {in1[3:0],in0[3:0]};
//		wr_array[5] <= {in3[3:0],in2[3:0]};
//		wr_array[6] <= {in5[3:0],in4[3:0]};
//		wr_array[7] <= {4'b0000,ch1_filt[11:8]};
//		wr_array[8] <= ch1_filt[7:0];
//		wr_array[9] <= {4'b0000,ch2_filt[11:8]};
//		wr_array[10] <= ch2_filt[7:0];
//		wr_array[11] <= {4'b0000,ch3_filt[11:8]};
//		wr_array[12] <= ch3_filt[7:0];
//		wr_array[13] <= {4'b0000,ch4_filt[11:8]};
//		wr_array[14] <= ch4_filt[7:0];
//		wr_array[15] <= {4'b0000,d1[11:8]};
//		wr_array[16] <= d1[7:0];
//		wr_array[17] <= {4'b0000,d2[11:8]};
//		wr_array[18] <= d2[7:0];
//		wr_array[19] <= I1_ref_input_pi[19:12];
//		wr_array[20] <= I1_ref_input_pi[11:4];
//		wr_array[21] <= I2_ref_input_pi[19:12];
//		wr_array[22] <= I2_ref_input_pi[11:4];
		
	localparam IDLE    = 2'b00;
	localparam TX_BYTE = 2'b01;
	localparam TX_WAIT = 2'b10;

	
	reg [4:0] byte_index = 0;
	reg [2:0] state = IDLE;
	reg [7:0] wr_array[0:N-1];
	//wire [7:0] tx_array_w [0:N-1];
	reg [7:0] wr_data_r;
	
	//wire [STREAM_WIDTH-1:0] w_tx_stream;

	//assign tx_array_w = tx_array;
	
//	reverse_stream #(.N(STREAM_WIDTH)) rev_stream_inst(
//		.in(tx_stream),
//		.out(tx_stream_r)
//		);

	assign wr_data = wr_data_r;
		
//	reverse_stream #(.N(8)) rev_byte_inst(
//		.in(wr_data_r),
//		.out(wr_data)
//		);
	
always @(posedge clk)
    begin
       
      case (state)
			IDLE :
					begin
						wr <= 1'b0;
						byte_index <= 0;
						if (init_tx)
						begin
							//wr = 1'b1;
							//byte_index = 0;
							wr_array[0] <= b1;
							wr_array[1] <= b2;
							wr_array[2] <= b3;
							wr_array[3] <= b4;
							wr_array[4] <= b5;
							wr_array[5] <= b6;
							wr_array[6] <= b7;
							wr_array[7] <= b8;
							wr_array[8] <= b9;
							wr_array[9] <= b10;
							wr_array[10] <= b11;
							wr_array[11] <= b12;
							wr_array[12] <= b13;
							wr_array[13] <= b14;
							wr_array[14] <= b15;
							wr_array[15] <= b16;
							wr_array[16] <= b17;
							wr_array[17] <= b18;
							wr_array[18] <= b19;
							wr_array[19] <= b20;
							wr_array[20] <= b21;
							wr_array[21] <= b22;
							wr_array[22] <= b23;
							state <= TX_BYTE;
						end
					end
			
			TX_BYTE:
					begin
						//wr = 1'b1;
						wr_data_r <= wr_array[byte_index];
						state <= TX_WAIT;
					end

			TX_WAIT:
					begin
						if (tx_Active || tx_Done)
						begin
							wr <= 1'b0;
						end else begin
							wr <= 1'b1;
						end
						
						if (tx_Done)
						begin
							if (byte_index == N-1)
							begin
								byte_index <= 0;
								state <= IDLE;
							end else begin
								byte_index <= byte_index + 5'd1;
								state <= TX_BYTE;
							end
						end else begin
							state <= TX_WAIT;
						end
					end
					

				default: state <= IDLE;
			endcase
		end
endmodule