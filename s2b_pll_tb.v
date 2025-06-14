//////////////////////////////////////////////////////////////////////
// File Downloaded from http://www.nandland.com
//////////////////////////////////////////////////////////////////////
 
// This testbench will exercise both the UART Tx and Rx.
// It sends out byte 0xAB over the transmitter
// It then exercises the receive by receiving byte 0x3F
`timescale 1ns/1ps
 
`include "Stream2Byte.v"
`include "uart_tx.v"
`include "loop_ctrl_clk.v"
`include "start_tx.v"
 
module s2b_pll_tb ();
 
  // Testbench uses a 10 MHz clock
  // Want to interface to 115200 baud UART
  // 10000000 / 115200 = 87 Clocks Per Bit.
  parameter c_CLOCK_PERIOD_NS = 20;
  parameter c_CLKS_PER_BIT = 52;
  parameter c_N = 6;
  
  //parameter c_BIT_PERIOD      = 8600;
   
  reg r_Clock = 1'b0;
  reg i_init_tx = 1'b0;
  wire w_Tx_Done;
  wire [7:0] o_wr_data;
  wire i_Active;
  //wire pwm_clk;
  wire loop_clk;
  //wire [7:0] w_Rx_Byte;
  wire init_tx;
  wire [9:0] milis;
  wire [9:0] microsec;
   
 
  // Takes in input byte and serializes it 
//  task UART_WRITE_BYTE;
//    input [7:0] i_Data;
//    integer     ii;
//    begin
//       
//      // Send Start Bit
//      r_Rx_Serial <= 1'b0;
//      #(c_BIT_PERIOD);
//      #200;
//       
//       
//      // Send Data Byte
//      for (ii=0; ii<8; ii=ii+1)
//        begin
//          r_Rx_Serial <= i_Data[ii];
//          #(c_BIT_PERIOD);
//        end
//       
//      // Send Stop Bit
//      r_Rx_Serial <= 1'b1;
//      #(c_BIT_PERIOD);
//     end
//  endtask // UART_WRITE_BYTE
   
  
	Stream2Byte #(.NA(3), .NB(3), .STREAM_A_WIDTH(24), .STREAM_B_WIDTH(24)) STREAM2BYTE_INST
	  (.clk(r_Clock),
		.init_tx(init_tx),
		.tx_Active(i_Active),
		.tx_Done(w_Tx_Done),
		.tx_stream({6'b000000,microsec[9:8],microsec[7:0],8'b0100_0100}),
		.tx_stream_b({6'b000000,milis[9:8],milis[7:0],6'b010100,2'b00}),
		.wr(o_wr),
		.wr_data(o_wr_data)
		); 
 
//  uart_rx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) UART_RX_INST
//    (.i_Clock(r_Clock),
//     .i_Rx_Serial(r_Rx_Serial),
//     .o_Rx_DV(),
//     .o_Rx_Byte(w_Rx_Byte)
//     );
//   
  uart_tx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) UART_TX_INST
    (.i_Clock(r_Clock),
     .i_Tx_DV(o_wr && i_init_tx),
     .i_Tx_Byte(o_wr_data),
     .o_Tx_Active(i_Active),
     .o_Tx_Serial(),
     .o_Tx_Done(w_Tx_Done)
     );
 
loop_ctrl_clk LOOP_CLOCK(
		.clk(r_Clock),
		.loop_clk(loop_clk)
		);
		
start_tx #(.CR(25)) INIT_TX(
					.clk(loop_clk),
					.rst(!i_init_tx),
					.microsec(microsec),
					.milis(milis),
					.init_wr(init_tx)
					);
   
  always
    #(c_CLOCK_PERIOD_NS/2) r_Clock <= !r_Clock;
	 

   
  // Main Testing:
  initial
    begin
      #15000 i_init_tx <= 1'b1; 
      // Tell UART to send a command (exercise Tx)
      @(posedge r_Clock);
      @(posedge r_Clock);
      //i_init_tx <= 1'b1;
      //r_Tx_Byte <= 8'hAB;
      @(posedge r_Clock);
		@(posedge r_Clock);
      //i_init_tx <= 1'b0;
//      @(posedge w_Tx_Done);
//       
//      // Send a command to the UART (exercise Rx)
//      @(posedge r_Clock);
//      UART_WRITE_BYTE(8'h3F);
//      @(posedge r_Clock);
             
      // Check that the correct command was received
//      if (w_Rx_Byte == 8'h3F)
//        $display("Test Passed - Correct Byte Received");
//      else
//        $display("Test Failed - Incorrect Byte Received");
       
    end
   
endmodule