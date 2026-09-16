// Parameterisable UART transmitter, 8-N-1.
//
// A pulse on data_valid starts sending byte_to_send. tx_active stays high for
// the duration, and tx_done pulses for one clock when the byte has gone.
//
// From Nandland.
//
//   CLKS_PER_BIT  Clock cycles per UART bit: f(clk) / baud rate. At 50 MHz and
//                 115200 baud that is 434.
//   clk           Clock.
//   data_valid    One-cycle pulse to start a transmission.
//   byte_to_send  The byte to send.
//   tx_active     High while the transmitter is busy.
//   serial_data   The serial output line. Idles high.
//   tx_done       One-cycle pulse when the byte has been sent.

`timescale 1ns / 1ps

module uart_tx #(
    parameter CLKS_PER_BIT
) (
    input            clk         ,
    input            data_valid  ,
    input      [7:0] byte_to_send,
    output           tx_active   ,
    output reg       serial_data ,
    output           tx_done
);

  //------------------------------------------------------------------
  // FSM states
  //------------------------------------------------------------------
  localparam s_IDLE         = 3'b000;  // idle, line high, waiting
  localparam s_TX_START_BIT = 3'b001;  // sending the start bit
  localparam s_TX_DATA_BITS = 3'b010;  // sending the eight data bits
  localparam s_TX_STOP_BIT  = 3'b011;  // sending the stop bit
  localparam s_CLEANUP      = 3'b100;  // cleanup state that generates tx_done

  //------------------------------------------------------------------
  // Internal state, counters and data
  //------------------------------------------------------------------
  reg [2:0] r_SM_Main     = s_IDLE;  // current FSM state
  reg [8:0] r_Clock_Count = 0     ;  // clock cycles, to time each bit
  reg [2:0] r_Bit_Index   = 0     ;  // which data bit, 0 to 7
  reg [7:0] r_Tx_Data     = 0     ;  // byte being transmitted
  reg       r_Tx_Done     = 0     ;  // internal tx_done
  reg       r_Tx_Active   = 0     ;  // internal tx_active

  //------------------------------------------------------------------
  // Transmit FSM
  //------------------------------------------------------------------
  always @(posedge clk) begin
    case (r_SM_Main)
      s_IDLE: begin
        serial_data   <= 1'b1;  // the line idles high
        r_Tx_Done     <= 1'b0;
        r_Clock_Count <= 0   ;
        r_Bit_Index   <= 0   ;

        if (data_valid == 1'b1) begin
          r_Tx_Active <= 1'b1          ;
          r_Tx_Data   <= byte_to_send  ;
          r_SM_Main   <= s_TX_START_BIT;
        end else begin
          r_SM_Main <= s_IDLE;
        end
      end

      // Start bit, 0.
      s_TX_START_BIT: begin
        serial_data <= 1'b0;

        // Hold for CLKS_PER_BIT cycles, one bit period.
        if (r_Clock_Count < CLKS_PER_BIT - 1) begin
          r_Clock_Count <= r_Clock_Count  + 9'd1;
          r_SM_Main     <= s_TX_START_BIT    ;
        end else begin
          r_Clock_Count <= 0                 ;
          r_SM_Main     <= s_TX_DATA_BITS    ;
        end
      end

      // Data bits, LSB first.
      s_TX_DATA_BITS: begin
        serial_data <= r_Tx_Data[r_Bit_Index];

        if (r_Clock_Count < CLKS_PER_BIT - 1) begin
          r_Clock_Count <= r_Clock_Count  + 9'd1;
          r_SM_Main     <= s_TX_DATA_BITS    ;
        end else begin
          r_Clock_Count <= 0;

          // Check whether every bit has gone.
          if (r_Bit_Index < 7) begin
            r_Bit_Index <= r_Bit_Index    + 3'd1;
            r_SM_Main   <= s_TX_DATA_BITS    ;
          end else begin
            r_Bit_Index <= 0            ;
            r_SM_Main   <= s_TX_STOP_BIT;
          end
        end
      end

      // Stop bit, 1.
      s_TX_STOP_BIT: begin
        serial_data <= 1'b1;

        if (r_Clock_Count < CLKS_PER_BIT - 1) begin
          r_Clock_Count <= r_Clock_Count + 9'd1;
          r_SM_Main     <= s_TX_STOP_BIT    ;
        end else begin
          r_Tx_Done     <= 1'b1     ;
          r_Clock_Count <= 0        ;
          r_SM_Main     <= s_CLEANUP;
          r_Tx_Active   <= 1'b0     ;
        end
      end

      // One cycle, so tx_done lasts exactly one pulse.
      s_CLEANUP: begin
        r_Tx_Done <= 1'b0  ;  // tx_done lasts one cycle only.
        r_SM_Main <= s_IDLE;
      end

      default: begin
        r_SM_Main <= s_IDLE;
      end
    endcase
  end

  //------------------------------------------------------------------
  // Outputs
  //------------------------------------------------------------------
  assign tx_active = r_Tx_Active;
  assign tx_done   = r_Tx_Done  ;

endmodule
