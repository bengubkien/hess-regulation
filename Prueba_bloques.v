 // This testbench will exercise both the UART Tx and Rx.
// It sends out byte 0xAB over the transmitter
// It then exercises the receive by receiving byte 0x3F
`timescale 1ns/10ps
 
`include "KLV_tx.v"
`include "KLV_package.v"
`include "uart_tx.v"
`include "uart_rx.v"
`include "Rx_decoder.v"
 
module Prueba_bloques ();
 
  // Testbench uses a 10 MHz clock
  // Want to interface to 115200 baud UART
  // 10000000 / 115200 = 87 Clocks Per Bit.
  parameter c_CLOCK_PERIOD_NS = 4000;
  parameter c_CLOCK_PERIOD_NS_tick = 20;
  parameter c_CLKS_PER_BIT = 50;
  //parameter c_BIT_PERIOD      = 8600;
  //------------------------------
  reg loop_clk = 1'b0;
  reg tick_clk = 1'b0;
  reg [7:0] rd_data;
  wire [(10*8)-1:0] wr_stream_klv;
  wire [7:0] Rx_command;
  wire [7:0] Rx_command_ref;
  wire [7:0] klv_len;
  //------------------------------  
  //reg init_tx=1'b0;
  wire tx_done;
  wire tx_Active;
  wire [7:0] wr_data;
  wire init_tx;
  wire wr;
  wire wr_ref;
  wire bytes_sent;
  wire [31:0] I1_ref_wr;
  wire [31:0] I2_ref_wr;
  wire [31:0] V1_ref_wr;
  wire [31:0] V2_ref_wr;
  wire bit_serial;
  wire bit_serial_entrada;
  wire [7:0]  byte_recibido;
  wire rxDV;
  //reg rx_data_available;
  wire [7:0] byte_completo_recibido;
  wire tx_done_entrada;
  reg send;
//  wire flag;
//  wire select;
  //------------------------------  

  	uart_tx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) tx_entrada
   		(.i_Clock(tick_clk),
   		 .i_Tx_DV(/*1'b1),*/send),
		  .i_Tx_Byte(rd_data), 
		  .o_Tx_Active(),
		  .o_Tx_Serial(bit_serial_entrada),
		  .o_Tx_Done()
 		 );

	uart_rx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) rx(
   		.i_Clock(tick_clk),
   		.i_Rx_Serial(bit_serial_entrada),
   		.o_Rx_DV(rxDV),
		.o_Rx_Byte_fixed(byte_completo_recibido)
   		);

	Rx_decoder #()RX_COMMANDS_INST
		(.clk(tick_clk),
		.dvrx(rxDV),
		.ref_sent(bytes_sent),
		.Rx_data(byte_completo_recibido),
                //.i_flag(flag),
		.rx_command(Rx_command),
		//.select(),
		.tx_ref(Rx_command_ref),
		.Isc_ref(I1_ref_wr),
		.Ibat_ref(I2_ref_wr),
		.Vsc_ref(V1_ref_wr),
		.Vbus_ref(V2_ref_wr)
		);



/*
	Rx_references #() Rx_ref_INST
	 	(.clk(tick_clk),
   		.i_rx_ref(Rx_ref),
  		.i_I1_ref(I1_ref_wr),
   		.i_I2_ref(I2_ref_wr),
   		.i_V1_ref(V1_ref_wr),
   		.i_V2_ref(V2_ref_wr),
   		.init_tx(init_tx),
	 	.tx_Active(tx_Active),
	 	.tx_Done(tx_done),
	 	.wr(wr_ref),
   		.o_bytes_sent(bytes_sent),
	 	.o_KLV_tx_byte(wr_data_ref)
  		);
  */
	KLV_package #()KLV_PACKAGE_INST
		(.clk(loop_clk),
		.i_make_klv(bytes_sent),
		.i_command(Rx_command),
		.i_ref_command(Rx_command_ref),
		.Isc({16'b0000000100000001}),
		.Vsc({16'b0000001100000011}),
		.Ibat({16'b0000011100000111}),
		.Vbus({16'b0000111100001111}),
		.Isc_ref(I1_ref_wr),//{32'b0000000100000001_0000000100000001}),
		.Vsc_ref(V1_ref_wr),//{32'b0000001100000011_0000001100000011}),
		.Ibat_ref(I2_ref_wr),//{32'b0000011100000111_0000011100000111}),
		.Vbus_ref(V2_ref_wr),//{32'b0000111100001111_0000111100001111}),
		.klv_data(wr_stream_klv),
		.klv_data_len(klv_len),
		.init_klv_sending(init_tx)
                //.flag(flag)
		);
 
	KLV_tx #() KLV_tx_INST
		(.clk(tick_clk),
		.init_tx(init_tx),
		.tx_Active(tx_Active),
		.tx_Done(tx_done),
		.tx_stream(wr_stream_klv),
		.tx_stream_len(klv_len),
		.wr(wr),
		.o_KLV_tx_byte(wr_data),
		.o_bytes_sent(bytes_sent)
		);

	uart_tx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) tx
   		(.i_Clock(tick_clk),
   		 .i_Tx_DV(wr),
		 .i_Tx_Byte(wr_data), 
		 .o_Tx_Active(tx_Active),
		 .o_Tx_Serial(bit_serial),
		 .o_Tx_Done(tx_done)
 		 );
 
  // Main Testing:   
  always
    #(c_CLOCK_PERIOD_NS/2)loop_clk <= !loop_clk;

  always
    #(c_CLOCK_PERIOD_NS_tick/2)tick_clk <= !tick_clk;
  
  initial begin
    forever begin/*
      @(posedge loop_clk);
      rd_data <= 8'b00000000;
      @(posedge loop_clk);
      rd_data <= 8'b00000001;
      @(posedge loop_clk);
      rd_data <= 8'b00000010;
      @(posedge loop_clk);
      rd_data <= 8'b00000011;
      @(posedge loop_clk);
      rd_data <= 8'b00000100;
      @(posedge loop_clk);
      rd_data <= 8'b00000101;
      @(posedge loop_clk);
      rd_data <= 8'b00000110;
      @(posedge loop_clk);
      rd_data <= 8'b00000111;*/
      send <= 1'b1;
      rd_data <= 8'b00001000;
      @(posedge loop_clk);
rd_data <= 8'b00000001;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      send <= 1'b1;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      rd_data <= 8'b00000001;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      rd_data <= 8'b00001010;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      send <=1'b0;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      rd_data <= 8'b00001011;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      rd_data <= 8'b00001100;
      @(posedge loop_clk);
      @(posedge loop_clk);
      send <= 1'b1;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      send <= 1'b0;
      //rd_data <= 8'b00001101;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      //rd_data <= 8'b00000001;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      //rd_data <= 8'b00000010;
      @(posedge loop_clk);
      @(posedge loop_clk);
      send <= 1'b0;
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      @(posedge loop_clk);
      rd_data <= 8'b00000011;
      @(posedge loop_clk);
      rd_data <= 8'b00000100;
      @(posedge loop_clk);
      rd_data <= 8'b00000101;
      @(posedge loop_clk);
      rd_data <= 8'b00000110;
      @(posedge loop_clk);
      rd_data <= 8'b00000111;

//
//@(posedge loop_clk);
//      init_tx <= 1'b0;
//      rd_data <= 8'b00000111;
//      @(posedge loop_clk);
//      rd_data <= 8'b00000001;
//      @(posedge loop_clk);
//      rd_data <= 8'b00000010;
//      @(posedge loop_clk);
//      rd_data <= 8'b00000011;
//      @(posedge loop_clk);
//      rd_data <= 8'b00000100;
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      rd_data <= 8'b00001011;
//      init_tx <= 1'b1;
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//      @(posedge loop_clk);
//



//      @(posedge loop_clk);
//      @(posedge loop_clk);
//	rd_data <= 8'b00000101;
//      @(posedge loop_clk);
//
//        rd_data <= 8'b00000010;
//	@(posedge loop_clk);
//       @(posedge loop_clk);
    end
  end
endmodule

