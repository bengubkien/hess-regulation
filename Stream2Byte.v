`timescale 1ns / 1ps

module Stream2Byte #(parameter NA=15,NB=8,STREAM_A_WIDTH=120,STREAM_B_WIDTH=64) (
		input clk,
		input init_tx,
		input tx_Active,
		input tx_Done,
		input [STREAM_A_WIDTH-1:0] tx_stream,
		input [STREAM_B_WIDTH-1:0] tx_stream_b,
		output reg wr,
		output [7:0] wr_data
		);
		
	localparam IDLE    	= 3'b000;
	localparam TX_BYTE_A = 3'b001;
	localparam TX_BYTE_B = 3'b010;
	localparam TX_WAIT_A = 3'b101;
	localparam TX_WAIT_B = 3'b100;
	
	reg [4:0] byte_index = 0;
	reg [2:0] state = IDLE;
	reg [STREAM_A_WIDTH-1:0] wr_stream;
	wire [STREAM_A_WIDTH-1:0] tx_stream_r;
	reg [STREAM_B_WIDTH-1:0] wr_stream_b;
	wire [STREAM_B_WIDTH-1:0] tx_stream_r_b;
	reg [7:0] wr_data_r;
	
	//wire [STREAM_WIDTH-1:0] w_tx_stream;

	assign tx_stream_r = tx_stream;
	assign tx_stream_r_b = tx_stream_b;
	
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
							wr_stream <= tx_stream_r;//{8'b0100_0100,in1[3:0],in0[3:0],milis[7:0],6'b010100,milis[9:8]};
							wr_stream_b <= tx_stream_r_b;
							state <= TX_BYTE_A;
						end
					end
			
			TX_BYTE_A:
					begin
						//wr = 1'b1;
						wr_data_r <= wr_stream[STREAM_A_WIDTH-1-8*byte_index-:8];
						state <= TX_WAIT_A;
					end

			TX_BYTE_B:
					begin
						//wr = 1'b1;
						wr_data_r <= wr_stream_b[STREAM_B_WIDTH-1-8*byte_index-:8];
						state <= TX_WAIT_B;
					end
					
			TX_WAIT_A:
					begin
						if (tx_Active || tx_Done)
						begin
							wr <= 1'b0;
						end else begin
							wr <= 1'b1;
						end
						
						if (tx_Done)
						begin
							if (byte_index == NA-1)
							begin
								byte_index <= 0;
								state <= TX_BYTE_B;//IDLE;
							end else begin
								byte_index <= byte_index + 5'd1;
								state <= TX_BYTE_A;
							end
						end else begin
							state <= TX_WAIT_A;
						end
					end
					
			TX_WAIT_B:
					begin
						if (tx_Active || tx_Done)
						begin
							wr <= 1'b0;
						end else begin
							wr <= 1'b1;
						end
						
						if (tx_Done)
						begin
							if (byte_index == NB-1)
							begin
								state <= IDLE;
							end else begin
								byte_index <= byte_index + 5'd1;
								state <= TX_BYTE_B;
							end
						end else begin
							state <= TX_WAIT_B;
						end
					end
				default: state <= IDLE;
			endcase
		end
endmodule