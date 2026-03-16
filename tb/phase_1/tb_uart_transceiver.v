//======================================================================
// @file       tb_uart_transceiver.v
// @brief      Testbench for the UART transmitter and receiver.
//             Verifies baud rate timing and basic loopback functionality.
//======================================================================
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
  // Test infrastructure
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
        $display("[FAIL] %0s (Actual: %h)", name, rx_byte);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT Instantiations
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
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.6: UART Loopback");
    $display("========================================");

    // Initial state
    tx_dv = 1'b0;
    tx_byte = 8'h00;
    repeat (10) @(posedge clk);

    // Test 1: Send 0xA5
    $display("  Sending 0xA5...");
    tx_byte = 8'hA5;
    tx_dv = 1'b1;
    @(posedge clk);
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk); // Ensure received_byte is updated
    check("Received byte matches 0xA5", rx_byte == 8'hA5);
    wait(tx_done);
    @(posedge clk);



    // Test 2: Send 0x5A
    $display("  Sending 0x5A...");
    tx_byte = 8'h5A;
    tx_dv = 1'b1;
    @(posedge clk);
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk);
    check("Received byte matches 0x5A", rx_byte == 8'h5A);
    wait(tx_done);
    @(posedge clk);


    // Test 3: Multiple bytes
    $display("  Sending back-to-back bytes...");
    tx_byte = 8'h12;
    tx_dv = 1'b1;
    @(posedge clk);
    tx_dv = 1'b0;
    wait(tx_done);
    @(posedge clk);
    
    tx_byte = 8'h34;
    tx_dv = 1'b1;
    @(posedge clk);
    tx_dv = 1'b0;
    
    wait(rx_dv); // Wait for 0x34
    repeat (2) @(posedge clk);
    check("Check 0x34 arrived", rx_byte == 8'h34);



    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" UART: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
