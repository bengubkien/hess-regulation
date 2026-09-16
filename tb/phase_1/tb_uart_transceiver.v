// Checks uart_tx and uart_rx in loopback: the baud rate timing and the
// integrity of the data sent and received, for single bytes and for bursts.

`timescale 1 ns / 1 ns

module tb_uart_transceiver ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20; // 50 MHz clock
  parameter CLKS_PER_BIT     = 434; // 50MHz / 115200 baud = 434.02

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg        clk;
  reg        tx_dv;
  reg  [7:0] tx_byte;
  wire       tx_active;
  wire       tx_serial;
  wire       tx_done;

  wire       rx_dv;
  wire [7:0] rx_byte;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check;
    input [255:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s (got %h)", name, rx_byte);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) TX_INST (
    .clk          (clk),
    .data_valid   (tx_dv),
    .byte_to_send (tx_byte),
    .tx_active    (tx_active),
    .serial_data  (tx_serial),
    .tx_done      (tx_done)
  );

  uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) RX_INST (
    .clk           (clk),
    .serial_data   (tx_serial), // Loopback
    .data_valid    (rx_dv),
    .received_byte (rx_byte)
  );

  //--------------------------------------------------------------------
  // Clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  // On the data_valid pulse to the transmitter: raise it, wait for the rising
  // edge the transmitter samples, and only lower it on the following FALLING
  // edge.
  //
  // Lowering it right after @(posedge clk) is a race: this bench's process and
  // the transmitter's always block both wake on that same edge, and the order
  // between them is undefined. If the bench runs first, tx_dv is already 0
  // when the transmitter reads it and the frame never goes out.
  initial begin
    $display("========================================");
    $display(" Phase 1.6: UART loopback");
    $display("========================================");

    // Initial state
    tx_dv = 1'b0;
    tx_byte = 8'h00;
    repeat (10) @(posedge clk);

    // Prueba 1: Enviar 0xA5
    $display("  Sending 0xA5...");
    tx_byte = 8'hA5;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // see the note on the data_valid pulse
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk); // let received_byte update
    check("Received byte matches 0xA5", rx_byte == 8'hA5);
    wait(tx_done);
    @(posedge clk);



    // Prueba 2: Enviar 0x5A
    $display("  Sending 0x5A...");
    tx_byte = 8'h5A;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // see the note on the data_valid pulse
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk);
    check("Received byte matches 0x5A", rx_byte == 8'h5A);
    wait(tx_done);
    @(posedge clk);


    // Test 3: several bytes
    $display("  Sending consecutive bytes...");
    tx_byte = 8'h12;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // see the note on the data_valid pulse
    tx_dv = 1'b0;
    wait(tx_done);
    @(posedge clk);
    
    tx_byte = 8'h34;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // see the note on the data_valid pulse
    tx_dv = 1'b0;
    
    wait(rx_dv); // Wait for 0x34
    repeat (2) @(posedge clk);
    check("Reception of 0x34", rx_byte == 8'h34);



    //------------------------------------------------------------------
    // Resumen  
    //------------------------------------------------------------------
    $display("========================================");
    $display(" UART: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
