`timescale 1ns/1ns

`include "../KLV_package.v"
`include "../KLV_tx.v"
`include "../uart_tx.v"

module tb_klv_tx ();
 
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
  reg reset_n;
  wire bytes_sent;
  reg [7:0] Rx_command;
  reg [7:0] Rx_command_ref;
  reg [31:0] Isc_ref;
  reg [31:0] Ibat_ref;
  reg [31:0] Vsc_ref;
  reg [31:0] Vbus_ref;
  wire [7:0] klv_len;
  wire [(10*8)-1:0] wr_stream_klv;
  wire init_tx;

  //------------------------------  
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
        reset_n <= 1'b1;
        Isc_ref <=  32'hcccccccc;
        Ibat_ref <= 32'hdddddddd;
        Vsc_ref <=  32'heeeeeeee;
        Vbus_ref <= 32'hffffffff;
        Rx_command_ref <= 8'h0c;
        #5000000
        Rx_command_ref <= 8'h0d;
        #2500000
        reset_n <= 1'b0;
        #2500000
        reset_n <= 1'b1;
        Rx_command_ref <= 8'h0e;
        #5000000
        Rx_command_ref <= 8'h0f;
        #2500000

        // paquetes de mediciones
        Rx_command <= 8'h01;
        #2500000
        Rx_command_ref <= 8'h00;
        #2500000
        reset_n <= 1'b0;
        #2500000

        $stop;
        end
    end
endmodule