/**
 * @file klv_tx.v
 * @brief Byte-by-byte KLV packet transmitter feeding `uart_tx`.
 * @ingroup communication
 *
 * Captures `klv_packet` and `klv_packet_len` on `start_packet_tx`, then shifts
 * out each byte to `uart_tx` while holding `packet_tx_done` low until done.
 *
 * @param clk              50 MHz UART clock.
 * @param reset_n          Synchronous, active low.
 * @param start_packet_tx  Synchronised start pulse.
 * @param uart_tx_active   High while `uart_tx` is shifting a byte.
 * @param uart_tx_done     1-cycle pulse from `uart_tx` per completed byte.
 * @param klv_packet       Packet buffer (up to 12 bytes).
 * @param klv_packet_len   Packet length in bytes.
 * @param data_valid       1-cycle byte-transmit pulse to `uart_tx`.
 * @param packet_tx_done   High when idle; low while transmitting.
 * @param klv_tx_byte      Current byte presented to `uart_tx`.
 */

`timescale 1ns / 1ps

module klv_tx (
    input                 clk            ,
    input                 reset_n        ,
    input                 start_packet_tx,
    input                 uart_tx_active ,
    input                 uart_tx_done   ,
    input      [12*8-1:0] klv_packet     ,
    input      [     7:0] klv_packet_len ,
    output reg            data_valid     ,
    output reg            packet_tx_done ,
    output     [     7:0] klv_tx_byte
);

  //------------------------------------------------------------------
  // FSM states
  //------------------------------------------------------------------
  localparam IDLE    = 2'b00;  // idle, waiting for a new packet
  localparam TX_BYTE = 2'b01;  // present the next byte
  localparam TX_WAIT = 2'b10;  // wait for the UART to finish the current byte


  //------------------------------------------------------------------
  // Internal registers
  //------------------------------------------------------------------
  reg  [ 4:0] byte_index       = 0   ;  // which byte is going out
  reg  [ 2:0] state            = IDLE;  // current FSM state
  reg  [95:0] klv_packet_r           ;  // packet being transmitted
  reg  [ 7:0] klv_packet_len_r       ;  // its length
  reg  [ 7:0] klv_tx_byte_r          ;  // output byte

  // Wires intermedios
  wire [95:0] klv_packet_data_valid;
  wire [ 7:0] klv_packet_len_data_valid;
  
  assign klv_packet_data_valid     = klv_packet    ;
  assign klv_packet_len_data_valid = klv_packet_len;

  // Output from the internal register.
  assign klv_tx_byte               = klv_tx_byte_r ;


  //------------------------------------------------------------------
  // FSM: one byte at a time
  //------------------------------------------------------------------
  always @(posedge clk) begin
    if (!reset_n) begin
      state <= IDLE;
      klv_tx_byte_r <= 8'b0;
    end else begin
      case (state)
        IDLE: begin
          data_valid <= 1'b0    ;
          byte_index <= 0       ;
          packet_tx_done <= 1'b1;
          if (start_packet_tx) begin
            //data_valid = 1'b1;
            //byte_index = 0;
            klv_packet_r     <= klv_packet_data_valid    ;//{8'b0100_0100,in1[3:0],in0[3:0],milis[7:0],6'b010100,milis[9:8]};
            klv_packet_len_r <= klv_packet_len_data_valid;
            packet_tx_done   <= 1'b0                     ;
            state            <= TX_BYTE                  ;
          end
        end

        TX_BYTE: begin
          //data_valid = 1'b1;
          klv_tx_byte_r <= klv_packet_r[12*8-1-8*byte_index-:8];
          state         <= TX_WAIT                             ;
        end

        TX_WAIT: begin
          if (uart_tx_active || uart_tx_done) data_valid <= 1'b0;
          else data_valid                                <= 1'b1;

          if (uart_tx_done) begin
            if (byte_index == klv_packet_len_r - 1) begin
              packet_tx_done <= 1'b1;
              klv_tx_byte_r  <= 8'b0;
              state          <= IDLE;
            end else begin
              byte_index <= byte_index + 5'd1;
              state      <= TX_BYTE          ;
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
