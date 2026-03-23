//======================================================================
// @file       tb_communication_subsystem.v
// @brief      Full Integration Testbench for the Communications Subsystem.
//             Tests UART Command → Decoder → KLV Packer → KLV TX loop.
//======================================================================
`timescale 1 ns / 1 ns

module tb_communication_subsystem ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;   // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000; // 5 us
  parameter CLKS_PER_BIT     = 100;  // High speed for sim

  //--------------------------------------------------------------------
  // Signals
  //--------------------------------------------------------------------
  reg clk;
  reg clk_loop;
  reg reset_n;
  reg ref_load;
  
  // Input Stage (Simulator PC -> FPGA)
  reg        pc_tx_dv;
  reg  [7:0] pc_tx_byte;
  wire       pc_to_fpga_serial;
  
  // Output Stage (FPGA -> Simulator PC)
  wire       fpga_to_pc_serial;
  wire       pc_rx_dv;
  wire [7:0] pc_rx_byte;

  // Interconnects
  wire rx_dv_pulse;
  wire [7:0] rx_byte_bus;
  wire [7:0] rx_command;
  wire [7:0] tx_ref;
  wire [31:0] i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref;
  
  wire [79:0] klv_packet;
  wire [7:0]  klv_len;
  wire        init_tx;
  wire        klv_uart_dv;
  wire [7:0]  klv_tx_byte;
  wire        klv_tx_active_wire;
  wire        klv_tx_done_wire;
  wire        bytes_sent;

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

  task pc_send_byte;
    input [7:0] b;
    begin
      pc_tx_byte = b;
      pc_tx_dv = 1'b1;
      @(posedge clk);
      pc_tx_dv = 1'b0;
      wait(RX_FPGA.data_valid);
      @(posedge clk);
    end
  endtask

  //--------------------------------------------------------------------
  // FPGA Modules
  //--------------------------------------------------------------------

  //--------------------------------------------------------------------
  // DUT: Full Communication Subsystem
  //--------------------------------------------------------------------
  communication_subsystem DUT (
    .clk              (clk),
    .loop_clk         (clk_loop),
    .enable           (reset_n),
    .ref_load_trigger (ref_load),
    .uart_rx_pin      (pc_to_fpga_serial),
    .uart_tx_pin      (fpga_to_pc_serial),
    // Static test data for telemetry
    .adc_channel_1    (12'hAAA), // i_sc
    .adc_channel_2    (12'hBBB), // v_sc
    .adc_channel_3    (12'hCCC), // i_bat
    .adc_channel_4    (12'hDDD), // v_bus
    // Ref outputs
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref)
  );

  //--------------------------------------------------------------------
  // Simulator "PC" Modules (Baud rate must match DUT's 54 clks/bit)
  //--------------------------------------------------------------------
  localparam BAUD_CLKS = 54;

  uart_tx #(.CLKS_PER_BIT(BAUD_CLKS)) TX_PC (
    .clk          (clk),
    .data_valid   (pc_tx_dv),
    .byte_to_send (pc_tx_byte),
    .tx_active    (),
    .serial_data  (pc_to_fpga_serial),
    .tx_done      ()
  );

  uart_rx #(.CLKS_PER_BIT(BAUD_CLKS)) RX_PC (
    .clk           (clk),
    .serial_data   (fpga_to_pc_serial),
    .data_valid    (pc_rx_dv),
    .received_byte (pc_rx_byte)
  );

  //--------------------------------------------------------------------
  // Clock generation
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD/2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 3 — TB 3.3: Full Comms Loop");
    $display("========================================");

    reset_n = 1'b0;
    ref_load = 1'b0;
    pc_tx_dv = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;

    // Test 1: Send Data Request (Command 0x01: i_sc)
    // Expect: 0xFF, 0x12, 0xAA, 0xAA
    $display("  Sending Req: i_sc (0x01)...");
    pc_send_byte(8'h01);
    
    // Wait for response on PC RX
    wait(pc_rx_dv); 
    repeat (2) @(posedge clk);
    check("Resp Part 1: Header 0xFF", pc_rx_byte == 8'hFF);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 2: Key/Len 0x12", pc_rx_byte == 8'h12);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 3: Data MSB 0xAA", pc_rx_byte == 8'hAA);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 4: Data LSB 0xAA", pc_rx_byte == 8'hAA);


    //------------------------------------------------------------------
    // Summary
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Full Comms: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILURES ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
