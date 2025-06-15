 // This testbench will exercise both the UART Tx and Rx.
// It sends out byte 0xAB over the transmitter
// It then exercises the receive by receiving byte 0x3F
`timescale 1ns/1ns

`include "../uart_tx.v"
`include "../uart_rx.v"
 
module tb_uart ();
 
  // Testbench uses a 10 MHz clock
  // Want to interface to 115200 baud UART
  // 10000000 / 115200 = 87 Clocks Per Bit.
  parameter c_CLOCK_PERIOD_NS_tick = 20;
  parameter c_CLKS_PER_BIT = 54;
  //------------------------------
  reg tick_clk = 1'b0;
  reg [7:0] rd_data;
  wire bit_serial_entrada;
  wire rxDV;
  wire [7:0] byte_completo_recibido;
  wire tx_active;
  wire tx_done;
  reg send;

  uart_tx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) tx_entrada
  	(.i_Clock(tick_clk),
  	 .i_Tx_DV(send),
	  .i_Tx_Byte(rd_data), 
	  .o_Tx_Active(tx_active),
	  .o_Tx_Serial(bit_serial_entrada),
	  .o_Tx_Done(tx_done)
 	  );

	uart_rx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) rx(
   	.i_Clock(tick_clk),
   	.i_Rx_Serial(bit_serial_entrada),
   	.o_Rx_DV(rxDV),
		.o_Rx_Byte_fixed(byte_completo_recibido)
   	);
  // Main Testing:

  always
    #(c_CLOCK_PERIOD_NS_tick/2)tick_clk <= !tick_clk;
  
  initial begin
    forever begin
      rd_data <= 8'b00001000;
      #50
      send <= 1'b1;
      #50000
      $stop;
    end
  end
endmodule

