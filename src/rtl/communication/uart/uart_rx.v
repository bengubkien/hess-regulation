/**
 * @file uart_rx.v
 * @brief Parameterisable 8-N-1 UART receiver (2-FF input sync, mid-bit sample).
 * @ingroup communication
 *
 * Adapted from Nandland. Detects the falling start edge, samples each bit at
 * the centre of `CLKS_PER_BIT`, and pulses `data_valid` for one clock cycle.
 *
 * @param CLKS_PER_BIT   `f(clk) / baud` (54 for 921600 baud at 50 MHz).
 * @param clk            50 MHz UART clock.
 * @param serial_data    Serial RX input (idles high).
 * @param data_valid     1-cycle pulse when a byte has been received.
 * @param received_byte  Received byte (valid with `data_valid`).
 */

`timescale 1ns / 1ps

module uart_rx #(
    parameter CLKS_PER_BIT
) (
    input            clk          ,
    input            serial_data  ,
    output           data_valid   ,
    output reg [7:0] received_byte
);

  //------------------------------------------------------------------
  // FSM states
  //------------------------------------------------------------------
  localparam s_IDLE         = 3'b000;  // idle, waiting for a start bit
  localparam s_RX_START_BIT = 3'b001;  // checking and timing the start bit
  localparam s_RX_DATA_BITS = 3'b010;  // sampling the eight data bits
  localparam s_RX_STOP_BIT  = 3'b011;  // checking and timing the stop bit
  localparam s_CLEANUP      = 3'b100;  // present the data and raise the output pulse

  //------------------------------------------------------------------
  // Internal state, counters and data
  //------------------------------------------------------------------
  reg       r_Rx_Data_R   = 1'b1  ;  // first synchroniser stage
  reg       r_Rx_Data     = 1'b1  ;  // second synchroniser stage
  reg [8:0] r_Clock_Count = 0     ;  // clock cycles, to time each bit
  reg [2:0] r_Bit_Index   = 0     ;  // which data bit, 0 to 7
  reg [7:0] r_Rx_Byte     = 0     ;  // assembles the received byte
  reg       r_Rx_DV       = 0     ;  // internal data_valid
  reg [2:0] r_SM_Main     = s_IDLE;  // current FSM state

  //------------------------------------------------------------------
  // Two-flip-flop synchroniser for the serial input
  //------------------------------------------------------------------
  // Guards against metastability bringing the asynchronous serial_data input
  // into the clk domain.
  always @(posedge clk) begin
    r_Rx_Data_R <= serial_data;
    r_Rx_Data   <= r_Rx_Data_R;
  end

  //------------------------------------------------------------------
  // Receive FSM
  //------------------------------------------------------------------
  always @(posedge clk) begin
    case (r_SM_Main)
      // Wait for a falling edge, the start bit.
      s_IDLE: begin
        r_Rx_DV       <= 1'b0;
        r_Clock_Count <= 0   ;
        r_Bit_Index   <= 0   ;

        if (r_Rx_Data == 1'b0) begin
          r_SM_Main <= s_RX_START_BIT;
        end else begin
          r_SM_Main <= s_IDLE;
        end
      end

      // Check the start bit is still low at the centre of the bit.
      s_RX_START_BIT: begin
        if (r_Clock_Count == (CLKS_PER_BIT - 1) / 2) begin
          if (r_Rx_Data == 1'b0) begin
            r_Clock_Count <= 0             ;  // reset the counter for the next bit
            r_SM_Main     <= s_RX_DATA_BITS;
          end else begin
            r_SM_Main <= s_IDLE;  // Falso bit de inicio, vuelve a esperar.
          end
        end else begin
          r_Clock_Count <= r_Clock_Count  + 9'd1;
          r_SM_Main     <= s_RX_START_BIT    ;
        end
      end

      // Sample each data bit at its midpoint.
      s_RX_DATA_BITS: begin
        if (r_Clock_Count < CLKS_PER_BIT - 1) begin
          r_Clock_Count <= r_Clock_Count  + 9'd1;
          r_SM_Main     <= s_RX_DATA_BITS    ;
        end else begin
          r_Clock_Count          <= 0        ;
          r_Rx_Byte[r_Bit_Index] <= r_Rx_Data;

          // Check whether every bit has arrived.
          if (r_Bit_Index < 7) begin
            r_Bit_Index <= r_Bit_Index    + 3'd1;
            r_SM_Main   <= s_RX_DATA_BITS    ;
          end else begin
            r_Bit_Index <= 0            ;
            r_SM_Main   <= s_RX_STOP_BIT;
          end
        end
      end

      // Wait out the stop bit and check the line is high.
      s_RX_STOP_BIT: begin
        if (r_Clock_Count < CLKS_PER_BIT - 1) begin
          r_Clock_Count <= r_Clock_Count + 9'd1;
          r_SM_Main     <= s_RX_STOP_BIT    ;
        end else begin
          // The stop bit must be 1. If the line is not high the frame is
          // invalid, usually switching noise coupled into RX, and it is
          // discarded without raising data_valid.
          r_Rx_DV       <= (r_Rx_Data == 1'b1);
          r_Clock_Count <= 0        ;
          r_SM_Main     <= s_CLEANUP;
        end
      end

      // Present the received byte and raise data_valid.
      s_CLEANUP: begin
        r_SM_Main     <= s_IDLE;
        r_Rx_DV       <= 1'b0  ;
        // r_Rx_DV still holds the stop bit's verdict: a rejected frame must
        // not leave its byte on the output.
        if (r_Rx_DV) received_byte <= r_Rx_Byte;
      end

      default: begin
        r_SM_Main <= s_IDLE;
      end
    endcase
  end

  //------------------------------------------------------------------
  // data_valid output
  //------------------------------------------------------------------
  assign data_valid = r_Rx_DV;

endmodule
