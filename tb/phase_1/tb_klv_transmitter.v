// Checks klv_packer and klv_tx together:
//
//   - a telemetry row chunk is assembled, acknowledged exactly once and sent;
//   - a register response displaces telemetry, goes out exactly once, and does
//     not go out again after a long gap;
//   - a packet already under way cannot be corrupted from outside.
//
// The sequencer is emulated here, which allows forcing edge cases (nothing
// ready, data changing mid-transmission) that depend on the divider in the
// real module.

`timescale 1ns / 1ps

module tb_klv_transmitter;

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 20; // 50 MHz

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg         clk;
  reg         reset_n;
  reg         telem_run;
  reg         pack_trigger;

  reg         resp_req;
  reg  [95:0] resp_packet;
  wire        resp_ack;

  // Emulated sequencer interface
  reg  [95:0] chunk_packet;
  reg  [ 7:0] chunk_len;
  reg         chunk_valid;
  wire        chunk_take;

  wire [95:0] klv_packet;
  wire [7:0]  klv_packet_len;
  wire        send_trigger;

  wire        packet_tx_done;
  wire        uart_data_valid;
  wire [7:0]  klv_tx_byte;

  // UART emulation for the klv_tx handshake
  reg uart_tx_active;
  reg uart_tx_done;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer tx_guard = 0;
  integer take_count = 0;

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

  // All stimulus moves on the falling edge, away from the rising one that
  // the DUT samples. Released on the active edge, pack_trigger can be
  // see one cycle too many and the packer builds two packets where the bench
  // esperaba uno.
  task uart_byte;
    begin
      @(negedge clk); uart_tx_active = 1'b1;
      @(negedge clk); uart_tx_active = 1'b0;
                      uart_tx_done   = 1'b1;
      @(negedge clk); uart_tx_done   = 1'b0;
      @(negedge clk);
    end
  endtask

  // Mantiene el disparo exactamente `cycles` flancos activos.
  task trigger_for;
    input integer cycles;
    begin
      @(negedge clk);
      pack_trigger = 1'b1;
      repeat (cycles) @(posedge clk);
      @(negedge clk);
      pack_trigger = 1'b0;
    end
  endtask

  // Counts acknowledgement pulses to the sequencer: there must be exactly one
  // per packet taken, no more and no less.
  always @(negedge clk)
    if (reset_n && chunk_take) take_count = take_count + 1;

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  klv_packer PACKER (
    .clk            (clk),
    .reset_n        (reset_n),
    .telem_run      (telem_run),
    .pack_trigger   (pack_trigger),
    .resp_req       (resp_req),
    .resp_packet    (resp_packet),
    .resp_ack       (resp_ack),
    .chunk_packet   (chunk_packet),
    .chunk_len      (chunk_len),
    .chunk_valid    (chunk_valid),
    .chunk_take     (chunk_take),
    .klv_packet     (klv_packet),
    .klv_packet_len (klv_packet_len),
    .send_trigger   (send_trigger)
  );

  klv_tx TX_GEN (
    .clk             (clk),
    .reset_n         (reset_n),
    .start_packet_tx (send_trigger),
    .uart_tx_active  (uart_tx_active),
    .uart_tx_done    (uart_tx_done),
    .klv_packet      (klv_packet),
    .klv_packet_len  (klv_packet_len),
    .data_valid      (uart_data_valid),
    .packet_tx_done  (packet_tx_done),
    .klv_tx_byte     (klv_tx_byte)
  );

  //--------------------------------------------------------------------
  // Clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1.8: KLV transmitter");
    $display("========================================");

    reset_n = 1'b0;
    telem_run = 1'b0;
    pack_trigger = 1'b0;
    resp_req = 1'b0;
    resp_packet = 96'h0;
    uart_tx_active = 1'b0;
    uart_tx_done = 1'b0;
    // An ordinary row chunk: key 0, five words, ten bytes.
    chunk_packet = {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444, 16'h2222, 16'h5555};
    chunk_len    = 8'd12;
    chunk_valid  = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Test 1: a row chunk goes out whole
    //------------------------------------------------------------------
    $display("  Packing a row chunk (key 0)...");
    telem_run   = 1'b1;
    chunk_valid = 1'b1;
    // Two cycles: the selector moves to telemetry in the first and the
    // packet is built in the second. command_case is read one cycle after it
    // is written.
    trigger_for(2);
    check("Packer initiated send", send_trigger == 1'b1);
    check("Packet length is 12 bytes", klv_packet_len == 8'd12);
    check("the sequencer gets exactly one acknowledgement", take_count == 1);

    // Test 2: serialisation handshake
    $display("  Verifying Serialization...");
    wait(uart_data_valid);
    check("First byte ready (Header 0xFF)", klv_tx_byte == 8'hFF);

    uart_byte();

    wait(uart_data_valid);
    check("Second byte ready (key/length 0x0A)", klv_tx_byte == 8'h0A);

    check("KLV packet: key 0, five words",
          klv_packet == {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444,
                         16'h2222, 16'h5555});

    //------------------------------------------------------------------
    // Test 2b: the in-flight packet cannot be corrupted
    //------------------------------------------------------------------
    // The sequencer changes what it offers as soon as the packet is
    // acknowledged. If klv_tx read klv_packet instead of the copy it made at
    // the start,
    // the remaining bytes would come from the new packet and the row would
    // mixed. The offer is changed midway and the remaining bytes are checked
    // to be from the original packet.
    chunk_packet = {8'hFF, 8'h1A, 16'hAAAA, 16'hBBBB, 16'hCCCC, 16'hDDDD, 16'hEEEE};

    uart_byte();  // byte 2
    wait(uart_data_valid);
    check("byte 3 is still from the original packet", klv_tx_byte == 8'h11);
    uart_byte();
    wait(uart_data_valid);
    check("byte 4 is still from the original packet", klv_tx_byte == 8'h11);
    uart_byte();
    wait(uart_data_valid);
    check("byte 5 is still from the original packet", klv_tx_byte == 8'h33);

    // The packet is finished by acknowledging byte by byte. Forcing
    // TX_GEN.byte_index instead is not resolved the same way by every
    // simulator, because the FSM drives that register itself.
    tx_guard = 0;
    while (packet_tx_done !== 1'b1 && tx_guard < 20) begin
      uart_byte();
      tx_guard = tx_guard + 1;
    end
    check("Transmission complete", packet_tx_done == 1'b1);

    //------------------------------------------------------------------
    // Test 2c: with nothing ready, nothing is built
    //------------------------------------------------------------------
    // Tens of loop cycles pass between one row and the next with the
    // transmitter free. The packer must stay still and not repeat
    // the last packet.
    chunk_valid  = 1'b0;
    take_count   = 0;
    trigger_for(10);
    check("with no chunk ready nothing is acknowledged", take_count == 0);
    check("with no chunk ready no send is triggered", send_trigger == 1'b0);
    chunk_valid  = 1'b1;
    chunk_packet = {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444, 16'h2222, 16'h5555};

    //------------------------------------------------------------------
    // Test 3: the register bank response
    //------------------------------------------------------------------
    // The decoder hands it over fully assembled. The packer
    // only copies it, acknowledges it and gives it priority over telemetry.
    $display("  Register bank response...");
    pack_trigger = 1'b0;
    resp_packet  = {8'hFF, 8'h4A, 8'h01, 8'h00, 8'h00, 8'h00,
                    32'h0000008E, 8'h34, 8'h12};
    resp_req     = 1'b1;
    repeat (4) @(posedge clk);   // let the request cross the two flip-flops

    // The trigger is pulsed, not held: held, the packer builds one packet per
    // cycle and send_trigger stays high with no edges.
    trigger_for(2);
    repeat (2) @(posedge clk);
    check("the response displaces telemetry",
          klv_packet == {8'hFF, 8'h4A, 8'h01, 8'h00, 8'h00, 8'h00,
                         32'h0000008E, 8'h34, 8'h12});
    check("the response takes 12 bytes", klv_packet_len == 8'd12);
    check("the packer acknowledges the response", resp_ack == 1'b1);

    // Sent once: even with the request still high and the trigger repeated,
    // the response cannot go out again. What goes out is telemetry, and the
    // acknowledgement stands because the decoder has not withdrawn the
    // request yet.
    trigger_for(6);
    check("the response is not repeated while still acknowledged",
          klv_packet[87:80] == 8'h0A);
    check("the acknowledgement stands until the request falls", resp_ack == 1'b1);

    // With the request withdrawn, the acknowledgement falls.
    resp_req = 1'b0;
    repeat (6) @(posedge clk);
    check("the acknowledgement falls with the request", resp_ack == 1'b0);

    //------------------------------------------------------------------
    // Test 4: the response is not repeated after a long gap
    //------------------------------------------------------------------
    // The real case, and the one the acknowledgement guard alone does not
    // cover: while the packet goes out over the UART, pack_trigger stays low
    // for about 130 us and command_case is not updated. The acknowledgement,
    // by contrast, is withdrawn in about 12 us. If command_case still pointed
    // at the response when the transmitter frees up, a second copy would go
    // out with stale data.
    $display("  Long gap between packets...");
    resp_packet = {8'hFF, 8'h4A, 8'h02, 8'h00, 8'h00, 8'h13,
                   32'h01800000, 8'h56, 8'h78};
    resp_req    = 1'b1;
    repeat (4) @(posedge clk);
    trigger_for(2);                       // the transmitter becomes busy
    check("the second response goes out",
          klv_packet == {8'hFF, 8'h4A, 8'h02, 8'h00, 8'h00, 8'h13,
                         32'h01800000, 8'h56, 8'h78});

    // The decoder closes the handshake while the packet is still travelling.
    resp_req = 1'b0;
    repeat (10) @(posedge clk);
    check("the acknowledgement has been withdrawn", resp_ack == 1'b0);

    // A long gap, and only then is the transmitter freed.
    repeat (400) @(posedge clk);
    chunk_packet = {8'hFF, 8'h2A, 16'h9999, 16'h8888, 16'h7777, 16'h6666, 16'h5555};
    trigger_for(6);
    check("when the transmitter frees up, telemetry goes out, not the stale response",
          klv_packet[87:80] == 8'h2A);

    //------------------------------------------------------------------
    // Test 5: with telemetry stopped, no telemetry goes out
    //------------------------------------------------------------------
    // Register 0x01 at zero must silence the link, which is what
    // leaves the whole UART to an export that has not started.
    //
    // One packet can slip through: command_case is read one cycle after it
    // is written, so the first trigger after the stop still sees the old
    // selection. On the whole board not even that: the same bit
    // switches off the sequencer, which lowers chunk_valid, and the branch's
    // if does not
    // builds nothing. Here chunk_valid is forced high precisely to test the
    // worst case: a stale offer the packer should ignore.
    telem_run  = 1'b0;
    take_count = 0;
    trigger_for(10);
    check("stopped, at most the in-flight packet slips through", take_count <= 1);

    take_count = 0;
    trigger_for(10);
    check("stopped, nothing more is built", take_count == 0);
    check("stopped, no send is triggered", send_trigger == 1'b0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" KLV TX: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
