 // This testbench will exercise both the UART Tx and Rx.
// It sends out byte 0xAB over the transmitter
// It then exercises the receive by receiving byte 0x3F
`timescale 1ns/1ns

`include "../uart_tx.v"
`include "../uart_rx.v"
`include "../Rx_decoder.v"
 
module tb_decoder ();
 
  // Testbench uses a 10 MHz clock
  // Want to interface to 115200 baud UART
  // 10000000 / 115200 = 87 Clocks Per Bit.
  parameter c_CLOCK_PERIOD_NS_tick = 20;
  parameter c_CLKS_PER_BIT = 54;
  //------------------------------
  parameter c_CLOCK_PERIOD_NS = 4000;
  reg tick_clk = 1'b0;
  reg loop_clk = 1'b0;

  always
    #(c_CLOCK_PERIOD_NS/2)loop_clk <= !loop_clk;
  
  always
    #(c_CLOCK_PERIOD_NS_tick/2)tick_clk <= !tick_clk;

  reg [7:0] rd_data;
  wire bit_serial_entrada;
  wire rxDV;
  wire [7:0] byte_completo_recibido;
  wire tx_active;
  wire tx_done;
  reg send;

  wire [31:0] I_sc_ref;
  wire [31:0] I_bat_ref;
  wire [31:0] V_sc_ref;
  wire [31:0] V_bus_ref;
  reg reset_n;
  reg SW;
  reg bytes_sent;
  wire [7:0] tx_ref;
  wire [7:0] Rx_command;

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

  Rx_decoder RX_DECODER_INST
    (.clk(loop_clk),
    .clk_50(tick_clk),
    .reset_n(reset_n),
    .ref_load(SW),
    .dvrx(rxDV),
    .ref_sent(bytes_sent),
    .Rx_data(byte_completo_recibido),
    .rx_command(Rx_command),
    .tx_ref(tx_ref),
    .Isc_ref(I_sc_ref),
    .Ibat_ref(I_bat_ref),
    .Vsc_ref(V_sc_ref),
    .Vbus_ref(V_bus_ref)
    );

  // Main Testing:
  
  initial begin
    forever begin
      rd_data <= 8'b00000001;
      reset_n <= 1'b0;
      bytes_sent <= 1'b1;
      SW <= 1'b0;
      #50
      reset_n <= 1'b1;
      send <= 1'b1;
      #15000
      rd_data <= 8'h0b;
      SW <= 1'b1;
      #50;
      SW <= 1'b0;
      #70000
      SW <= 1'b1;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      SW <= 1'b0;
      rd_data <= 8'h08;
      #5000000
      SW <= 1'b1;
      #50;
      SW <= 1'b0;
      #70000
      #5000000
      // SW <= 1'b1;
      // #10000
      $stop;
    end
  end
endmodule

