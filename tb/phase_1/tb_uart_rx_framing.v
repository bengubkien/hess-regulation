// Frame validation for the UART receiver: only frames with a valid stop bit
// are accepted.
//
// The receiver used not to check the stop bit, so any noise burst with the
// right shape became a byte. This bench injects frames directly onto the
// serial line rather than through a loopback, so a deliberately broken stop
// bit can be produced.

`timescale 1 ns / 1 ns

module tb_uart_rx_framing ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD   = 20;                        // 50 MHz
  parameter CLKS_PER_BIT = 54;                        // 921600 baudios
  parameter BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD; // 1080 ns

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg        clk = 1'b0;
  reg        serial_line = 1'b1;   // the line idles high
  wire       data_valid;
  wire [7:0] received_byte;

  reg        dv_seen = 1'b0;
  reg        clear_dv = 1'b0;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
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

  // Inject a whole frame. stop_level = 1 makes it valid.
  task send_frame;
    input [7:0] b;
    input       stop_level;
    integer i;
    begin
      // Cleared on the falling edge, not just after the rising one: the
      // process driving dv_seen wakes on the same edge as this task and the
      // order between them is undefined, so clearing it there is lost on some
      // simulators, and test 2's rejected frame shows up with test 1's
      // dv_seen.
      clear_dv = 1'b1;
      @(posedge clk);
      @(negedge clk);
      clear_dv = 1'b0;
      serial_line = 1'b0;                 // start bit
      #(BIT_PERIOD);
      for (i = 0; i < 8; i = i + 1) begin
        serial_line = b[i];
        #(BIT_PERIOD);
      end
      serial_line = stop_level;           // stop bit
      #(BIT_PERIOD);
      serial_line = 1'b1;                 // back to idle
      #(2 * BIT_PERIOD);
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) DUT (
    .clk           (clk),
    .serial_data   (serial_line),
    .data_valid    (data_valid),
    .received_byte (received_byte)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  // received_byte updates one cycle after data_valid, so it is
  // records the pulse, and the byte is checked once the frame is done.
  always @(posedge clk) begin
    if (clear_dv) dv_seen <= 1'b0;
    else if (data_valid) dv_seen <= 1'b1;
  end

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1.8: UART RX frame validation");
    $display("========================================");

    #(4 * BIT_PERIOD);

    // Prueba 1: trama bien formada
    $display("  Valid frame 0xA5 (stop bit high)...");
    send_frame(8'hA5, 1'b1);
    check("a valid frame is accepted", dv_seen == 1'b1);
    check("the received byte is 0xA5", received_byte == 8'hA5);

    // Test 2: stop bit low -> invalid frame
    $display("  Frame with the stop bit low (0x3C)...");
    send_frame(8'h3C, 1'b0);
    check("a frame with no stop bit is rejected", dv_seen == 1'b0);
    check("received_byte does not change after a rejected frame",
          received_byte == 8'hA5);

    // Test 3: the receiver still works after rejecting a frame
    $display("  Valid frame 0x09 after the rejection...");
    send_frame(8'h09, 1'b1);
    check("the receiver recovers after an invalid frame", dv_seen == 1'b1);
    check("the received byte is 0x09", received_byte == 8'h09);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" UART RX framing: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display("ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
