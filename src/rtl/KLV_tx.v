`timescale 1ns / 1ps

module KLV_tx (
    input clk,
    input reset_n,
    input init_tx,
    input tx_Active,
    input tx_Done,
    input [10*8-1:0] tx_stream,
    input [7:0] tx_stream_len,
    output reg wr,
    output reg o_bytes_sent,
    output [7:0] o_KLV_tx_byte
);

  localparam IDLE = 2'b00;
  localparam TX_BYTE = 2'b01;
  localparam TX_WAIT = 2'b10;

  reg [4:0] byte_index = 0;
  reg [2:0] state = IDLE;
  reg [10*8-1:0] tx_stream_r;
  wire [10*8-1:0] tx_stream_wr;
  reg [7:0] o_KLV_tx_byte_r;

  reg [7:0] tx_stream_len_r;
  wire [7:0] tx_stream_len_wr;

  assign tx_stream_wr = tx_stream;
  assign tx_stream_len_wr = tx_stream_len;

  assign o_KLV_tx_byte = o_KLV_tx_byte_r;

  always @(posedge clk) begin
    if (!reset_n) begin
      state <= IDLE;
      o_KLV_tx_byte_r <= 8'b0;
    end else begin
      case (state)
        IDLE: begin
          wr <= 1'b0;
          byte_index <= 0;
          o_bytes_sent <= 1'b1;
          if (init_tx) begin
            //wr = 1'b1;
            //byte_index = 0;
            tx_stream_r <= tx_stream_wr;//{8'b0100_0100,in1[3:0],in0[3:0],milis[7:0],6'b010100,milis[9:8]};
            tx_stream_len_r <= tx_stream_len_wr;
            o_bytes_sent <= 1'b0;
            state <= TX_BYTE;
          end
        end

        TX_BYTE: begin
          //wr = 1'b1;
          o_KLV_tx_byte_r <= tx_stream_r[10*8-1-8*byte_index-:8];
          state <= TX_WAIT;
        end

        TX_WAIT: begin
          if (tx_Active || tx_Done) wr <= 1'b0;
          else wr <= 1'b1;

          if (tx_Done) begin
            if (byte_index == tx_stream_len_r - 1) begin
              o_bytes_sent <= 1'b1;
              o_KLV_tx_byte_r <= 8'b0;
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
  end
endmodule
