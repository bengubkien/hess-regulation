//======================================================================
// @file       tb_uart_rx_decoder.v
// @brief      Testbench for the UART RX Decoder.
//             Verifies command decoding and 32-bit reference reconstruction.
//======================================================================
`timescale 1 ns / 1 ns

module tb_uart_rx_decoder ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20; // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000; // 5 us (200 kHz)

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg         clk_50;
  reg         clk_loop;
  reg         reset_n;
  reg         ref_load;
  reg         data_valid;
  reg  [7:0]  received_byte;
  reg         ref_sent;
  
  wire [7:0]  rx_command;
  wire [7:0]  tx_ref;
  wire [31:0] i_sc_ref;
  wire [31:0] i_bat_ref;
  wire [31:0] v_sc_ref;
  wire [31:0] v_bus_ref;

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
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  // Task to simulate UART byte arrival
  task send_byte;
    input [7:0] b;
    begin
      received_byte = b;
      data_valid = 1'b1;
      @(posedge clk_50);
      data_valid = 1'b0;
      repeat (5) @(posedge clk_50); // Small gap
    end
  endtask

  //--------------------------------------------------------------------
  // DUT instantiation
  //--------------------------------------------------------------------
  uart_rx_decoder DUT (
    .clk           (clk_loop),
    .clk_50        (clk_50),
    .reset_n       (reset_n),
    .ref_load      (ref_load),
    .data_valid    (data_valid),
    .received_byte (received_byte),
    .ref_sent      (ref_sent),
    .rx_command    (rx_command),
    .tx_ref        (tx_ref),
    .i_sc_ref      (i_sc_ref),
    .i_bat_ref     (i_bat_ref),
    .v_sc_ref      (v_sc_ref),
    .v_bus_ref     (v_bus_ref)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk_50 = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk_50 = ~clk_50;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD/2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1 — TB 1.7: UART RX Decoder");
    $display("========================================");

    reset_n = 1'b0;
    ref_load = 1'b0;
    data_valid = 1'b0;
    ref_sent = 1'b0;
    repeat (10) @(posedge clk_50);
    reset_n = 1'b1;

    // Test 1: Simple Command (0x05)
    $display("  Sending Command 0x05...");
    send_byte(8'h05);
    check("rx_command matches 0x05", rx_command == 8'h05);

    // Test 2: Reference Update (Command 8: i_sc_ref)
    // Sending 0x08 followed by 0x12, 0x34, 0x56, 0x78
    $display("  Sending Ref Update (0x08) -> 0x12345678...");
    send_byte(8'h08); // Header
    send_byte(8'h12); // Byte 3
    send_byte(8'h34); // Byte 2
    send_byte(8'h56); // Byte 1
    send_byte(8'h78); // Byte 0
    
    // Pulse ref_load to apply
    repeat (5) @(posedge clk_loop);
    ref_load = 1'b1;
    @(posedge clk_loop);
    ref_load = 1'b0;
    repeat (5) @(posedge clk_loop);

    check("i_sc_ref matches 0x12345678", i_sc_ref == 32'h12345678);

    // Test 3: Slew Rate (Rate Limiter) Check for v_bus_ref
    // Sending 0x0B (v_bus_ref) -> 10.0V (10 * 2^20 = 10485760 = 0x00A00000)
    $display("  Sending v_bus_ref Update (0x0B) -> 10.0V...");
    send_byte(8'h0B);
    send_byte(8'h00);
    send_byte(8'hA0);
    send_byte(8'h00);
    send_byte(8'h00);

    ref_load = 1'b1;
    @(posedge clk_loop);
    ref_load = 1'b0;
    
    // Check that it's NOT 10V immediately
    check("v_bus_ref hasn't jumped immediately", v_bus_ref < 32'h00A00000);
    
    // Wait for slewing (0.001 step per clock)
    // To jump 10V (10485760 units) at 0.001*2^20 (1048 units) per clock
    // needs ~10000 clocks.
    repeat (5000) @(posedge clk_loop);
    $display("  After 5000 clks: v_bus_ref = %0d", v_bus_ref);
    check("v_bus_ref is halfway there", v_bus_ref > 32'h00400000 && v_bus_ref < 32'h00600000);
    
    repeat (6000) @(posedge clk_loop);
    check("v_bus_ref reached target 10V", v_bus_ref == 32'h00A00000);


    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Decoder: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
