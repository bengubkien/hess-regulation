`timescale 1ns/1ps
// Model different routing delays on packet data and its start indication.
module tb_telemetry_cdc;
  reg clk=0, loop_clk=0, enable=0;
  always #10 clk=~clk;
  always #2000 loop_clk=~loop_clk;
  reg start=0;
  reg [95:0] packet=96'hffffffffffffffffffffffff;
  localparam [95:0] EXPECTED=96'hff00123456789abcdef01234;
  communication_subsystem dut(.clk(clk),.loop_clk(loop_clk),
    .enable(enable),.uart_rx_pin(1'b1));
  initial begin
    force dut.init_tx=start;
    force dut.wr_stream_klv=packet;
    force dut.klv_len=8'd12;
    #100 enable=1;
    repeat(4) @(negedge clk);
    // The raw start reaches the destination just before its clock edge;
    // data arrives five ns later. This is within the new 20 ns data budget.
    #9 start=1;
    #5 packet=EXPECTED;
    #100;
    if(dut.KLV_TX_INST.klv_packet_r !== EXPECTED)
      $fatal(1,"telemetry captured a stale/torn packet before data settled");
    $display("PASS: telemetry waits for synchronized start before capturing packet");
    $finish;
  end
endmodule
