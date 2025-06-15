`timescale 1ns/1ns

`include "../Rx_decoder.v"
`include "../KLV_package.v"
`include "../KLV_tx.v"
`include "../uart_tx.v"
`include "../uart_rx.v"

module tb_coms ();
 
  // Testbench uses a 10 MHz clock
  // Want to interface to 115200 baud UART
  // 10000000 / 115200 = 87 Clocks Per Bit.
  parameter c_CLOCK_PERIOD_NS = 4000;
  parameter c_CLOCK_PERIOD_NS_tick = 20;
  parameter c_CLKS_PER_BIT = 50;
  //parameter c_BIT_PERIOD      = 8600;
  //------------------------------
  reg loop_clk = 1'b0;
  reg MAX10_CLK1_50 = 1'b0;

  //------------------------------  
  reg [7:0] rd_data;
  wire bit_serial_entrada;
  wire rxDV;
  wire [7:0] byte_completo_recibido;
  reg send;
  reg SW;

  reg reset_n;
  wire bytes_sent;
  wire [7:0] Rx_command;
  wire [7:0] Rx_command_ref;
  wire [31:0] Isc_ref;
  wire [31:0] Ibat_ref;
  wire [31:0] Vsc_ref;
  wire [31:0] Vbus_ref;
  wire [7:0] klv_len;
  wire [(10*8)-1:0] wr_stream_klv;
  wire init_tx;


  //------------------------------
  uart_tx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) tx_entrada
  	(.i_Clock(MAX10_CLK1_50),
  	 .i_Tx_DV(send),
	  .i_Tx_Byte(rd_data), 
	  .o_Tx_Active(),
	  .o_Tx_Serial(bit_serial_entrada),
	  .o_Tx_Done()
 	  );

	uart_rx #(.CLKS_PER_BIT(c_CLKS_PER_BIT)) rx(
   	.i_Clock(MAX10_CLK1_50),
   	.i_Rx_Serial(bit_serial_entrada),
   	.o_Rx_DV(rxDV),
		.o_Rx_Byte_fixed(byte_completo_recibido)
   	);

  Rx_decoder RX_DECODER_INST
    (.clk(loop_clk),
    .clk_50(MAX10_CLK1_50),
    .reset_n(reset_n),
    .ref_load(SW),
    .dvrx(rxDV),
    .ref_sent(bytes_sent),
    .Rx_data(byte_completo_recibido),
    .rx_command(Rx_command),
    .tx_ref(Rx_command_ref),
    .Isc_ref(Isc_ref),
    .Ibat_ref(Ibat_ref),
    .Vsc_ref(Vsc_ref),
    .Vbus_ref(Vbus_ref)
    );

	KLV_package #()KLV_PACKAGE_INST
		(.clk(loop_clk),
    .reset_n(reset_n),
		.i_make_klv(bytes_sent),
		.i_command(Rx_command),
		.i_ref_command(Rx_command_ref),
		.Isc({16'b0000000100000001}),
		.Vsc({16'b0000001100000011}),
		.Ibat({16'b0000011100000111}),
		.Vbus({16'b0000111100001111}),
		.Isc_ref(Isc_ref),
		.Vsc_ref(Ibat_ref),
		.Ibat_ref(Vsc_ref),
		.Vbus_ref(Vbus_ref),
		.klv_data(wr_stream_klv),
		.klv_data_len(klv_len),
		.init_klv_sending(init_tx)
		);

  wire tx_Active;
  wire tx_done;
  wire wr;
  wire [7:0] wr_data;

  KLV_tx KLV_TX_INST(
    .clk(MAX10_CLK1_50),
    .reset_n(reset_n),
    .init_tx(init_tx),
    .tx_Active(tx_Active),
    .tx_Done(tx_done),
    .tx_stream(wr_stream_klv),
    .tx_stream_len(klv_len),
    .wr(wr),
    .o_bytes_sent(bytes_sent),
    .o_KLV_tx_byte(wr_data)
    );
  
  uart_tx #(.CLKS_PER_BIT(54)) tx(
    .i_Clock(MAX10_CLK1_50),
    .i_Tx_DV(wr),
    .i_Tx_Byte(wr_data),
    .o_Tx_Active(tx_Active),
    .o_Tx_Serial(),
    .o_Tx_Done(tx_done)
    );

  // Main Testing:   
  always
    #(c_CLOCK_PERIOD_NS/2)loop_clk <= !loop_clk;
  
  always
    #(c_CLOCK_PERIOD_NS_tick/2)MAX10_CLK1_50 <= !MAX10_CLK1_50;

    initial begin
        forever begin
          // paquetes de referencias de referencias
        send <= 1'b1;
        reset_n <= 1'b1;
        rd_data <= 8'h08;
        SW <= 1'b0;
        @(negedge rxDV);
        @(negedge rxDV);
        @(negedge rxDV);
        @(negedge rxDV);
        @(negedge rxDV);
        @(negedge rxDV);
        SW <= 1'b1;
        rd_data <= 8'h01;
        @(posedge loop_clk);
        @(posedge loop_clk);
        @(posedge loop_clk);
        @(posedge loop_clk);
        SW <= 1'b0;
        @(posedge loop_clk);@(posedge loop_clk);@(posedge loop_clk);@(posedge loop_clk);

        #500000
        $stop;
        end
    end
endmodule