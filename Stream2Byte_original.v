`timescale 1ns / 1ps

module Stream2Byte_original #(parameter N=15,STREAM_WIDTH=120) (
		input clk,
		input init_tx,
		input tx_Active,
		input tx_Done,
		input [STREAM_WIDTH-1:0] tx_stream,
		output reg wr,
		output [7:0] wr_data
		);
		
	localparam IDLE    = 2'b00;
	localparam TX_BYTE = 2'b01;
	localparam TX_WAIT = 2'b10;

	
	reg [4:0] byte_index = 0;
	reg [2:0] state = IDLE;
	reg [STREAM_WIDTH-1:0] wr_stream;
	wire [STREAM_WIDTH-1:0] tx_stream_r;
	reg [7:0] wr_data_r;
	
	//wire [STREAM_WIDTH-1:0] w_tx_stream;

	assign tx_stream_r = tx_stream;
	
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
							state <= TX_BYTE;
						end
					end
			
			TX_BYTE:
					begin
						//wr = 1'b1;
						wr_data_r <= wr_stream[STREAM_WIDTH-1-8*byte_index-:8];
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