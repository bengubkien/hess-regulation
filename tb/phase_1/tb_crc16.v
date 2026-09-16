// Checks the CRC-16/MODBUS accumulator.
//
// The vectors are the same ones in hess-gui/gui/serial_protocol/framing.py.
// The duplication is deliberate: it is the only thing tying the two
// implementations together.
//
// The first is the canonical CRC-16/MODBUS check value for "123456789", which
// came from neither implementation and so cannot agree with both by accident.

`timescale 1 ns / 1 ns

module tb_crc16 ();

  parameter CLK_PERIOD = 20;  // 50 MHz

  reg         clk       ;
  reg         init      ;
  reg         data_valid;
  reg  [ 7:0] data_in   ;
  wire [15:0] crc       ;

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name     ;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  crc16 DUT (
      .clk       (clk       ),
      .init      (init      ),
      .data_valid(data_valid),
      .data_in   (data_in   ),
      .crc       (crc       )
  );

  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // One byte per cycle. The stimulus changes on the falling edge so it is
  // steady when the DUT samples it.
  //--------------------------------------------------------------------
  task feed;
    input       first;  // starts a new message
    input [7:0] b    ;
    begin
      @(negedge clk);
      init       = first;
      data_valid = 1'b1 ;
      data_in    = b    ;
      @(negedge clk);
      init       = 1'b0;
      data_valid = 1'b0;
    end
  endtask

  // The seven bytes of a command frame, without the CRC.
  task feed_command;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    begin
      feed(1'b1, 8'hAA          );
      feed(1'b0, op             );
      feed(1'b0, addr           );
      feed(1'b0, value[31:24]   );
      feed(1'b0, value[23:16]   );
      feed(1'b0, value[15: 8]   );
      feed(1'b0, value[ 7: 0]   );
    end
  endtask

  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1: CRC-16/MODBUS");
    $display("========================================");

    init       = 1'b0;
    data_valid = 1'b0;
    data_in    = 8'b0;
    @(negedge clk);

    //------------------------------------------------------------------
    // Canonical check value: "123456789" -> 0x4B37
    //------------------------------------------------------------------
    feed(1'b1, 8'h31); feed(1'b0, 8'h32); feed(1'b0, 8'h33);
    feed(1'b0, 8'h34); feed(1'b0, 8'h35); feed(1'b0, 8'h36);
    feed(1'b0, 8'h37); feed(1'b0, 8'h38); feed(1'b0, 8'h39);
    check("canonical check value 0x4B37", crc == 16'h4B37);

    //------------------------------------------------------------------
    // Frame vectors, the same as framing.CRC_VECTORS
    //------------------------------------------------------------------
    // AA 01 00 00 00 00 04  ->  0x1811   (write 4 to the configuration)
    feed_command(8'h01, 8'h00, 32'h00000004);
    check("AA 01 00 00 00 00 04 -> 0x1811", crc == 16'h1811);

    // AA 02 13 00 00 00 00  ->  0x2B95   (read the bus reference)
    feed_command(8'h02, 8'h13, 32'h00000000);
    check("AA 02 13 00 00 00 00 -> 0x2B95", crc == 16'h2B95);

    // AA 01 13 01 80 00 00  ->  0x0C95   (write 24.0 V in Q12.20)
    feed_command(8'h01, 8'h13, 32'h01800000);
    check("AA 01 13 01 80 00 00 -> 0x0C95", crc == 16'h0C95);

    // The response to the first vector, KLV header included.
    feed(1'b1, 8'hFF); feed(1'b0, 8'h4A); feed(1'b0, 8'h01);
    feed(1'b0, 8'h00); feed(1'b0, 8'h00); feed(1'b0, 8'h00);
    feed(1'b0, 8'h00); feed(1'b0, 8'h00); feed(1'b0, 8'h00);
    feed(1'b0, 8'h04);
    check("FF 4A 01 00 00 00 00 00 00 04 -> 0x98CA", crc == 16'h98CA);

    //------------------------------------------------------------------
    // init with no data leaves the accumulator at 0xFFFF
    //------------------------------------------------------------------
    @(negedge clk);
    init       = 1'b1;
    data_valid = 1'b0;
    @(negedge clk);
    init = 1'b0;
    check("init with no data resets to 0xFFFF", crc == 16'hFFFF);

    //------------------------------------------------------------------
    // One changed bit must change the CRC. A CRC that misses a single-bit
    // error is worse than none: it certifies the error.
    //------------------------------------------------------------------
    feed_command(8'h01, 8'h00, 32'h00000005);  // the 04 above, one bit different
    check("one different bit gives a different CRC", crc != 16'h1811);

    feed_command(8'h01, 8'h02, 32'h00000004);  // direccion 0x00 -> 0x02
    check("a different address gives a different CRC", crc != 16'h1811);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" CRC16: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FAILED ***", fail_count);
    else $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
