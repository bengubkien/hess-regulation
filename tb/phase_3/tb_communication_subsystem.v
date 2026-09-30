// Checks the whole loop: a frame in over UART, through the decoder, the
// register bank and the packer, and back out over UART.
//
// This is the only testbench where bytes travel the entire path, through two
// real UARTs and with no shortcuts. It checks:
//
//   1. A nine-byte command frame is received, verified and applied.
//   2. The response leaves on the wire as a KLV packet with key 4 and its own
//      CRC, and the CRC that arrives is the right one.
//   3. Telemetry still works, with the mode now selected by a write to
//      register 0x01.
//   4. The response takes priority over telemetry without interrupting it.
//   5. Noise on the RX line is not a command.

`timescale 1 ns / 1 ns

module tb_communication_subsystem ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;    // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000;  // 5 us

  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;
  localparam [7:0] ST_BAD_ADDR  = 8'h01;
  localparam [7:0] ST_READ_ONLY = 8'h02;

  localparam [7:0] REG_CONFIG   = 8'h00;
  localparam [7:0] REG_STREAM   = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_I_SC_REF = 8'h10;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_STATUS   = 8'h70;

  //--------------------------------------------------------------------
  // Signals
  //--------------------------------------------------------------------
  reg clk;
  reg clk_loop;
  reg reset_n;
  wire [15:0] control_config;

  // Entradas
  reg        pc_tx_dv;
  reg  [7:0] pc_tx_byte;

  // PWM switches. Physical on the board; here a register the bench moves to
  // see whether the status reaches the wire.
  reg  [1:0] pwm_enable = 2'b00;

  // The gains the loop would have in use. The bench moves them by hand to see
  // whether they reach the wire through 0x24-0x27. The values are the RTL
  // power-up gains, GAIN_LAMBDA_RST and GAIN_ALPHA_RST in uart_rx_decoder.v.
  reg [31:0] lam_sc_live = 32'h00000029;
  reg [31:0] alp_sc_live = 32'h00002000;
  reg [31:0] lam_bt_live = 32'h00000029;
  reg [31:0] alp_bt_live = 32'h00002000;

  // Internal control variables, at fixed recognisable values.
  reg signed [31:0] s_1_live = 32'h11112222;
  reg signed [31:0] s_2_live = 32'h33334444;
  reg        [11:0] d_1      = 12'h123;
  reg        [11:0] d_2      = 12'h456;

  wire signed [31:0] lambda_sc ;
  wire signed [31:0] alpha_sc  ;
  wire signed [31:0] lambda_bat;
  wire signed [31:0] alpha_bat ;
  wire       pc_to_fpga_serial;

  // Salidas
  wire       fpga_to_pc_serial;
  wire       pc_rx_dv;
  wire [7:0] pc_rx_byte;
  wire       pc_tx_active;

  // DUT outputs
  wire [31:0] i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref;

  // Bytes collected from a response
  reg [7:0] got [0:11];
  integer   k;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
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

  //--------------------------------------------------------------------
  // CRC-16/MODBUS, computed by the bench
  //--------------------------------------------------------------------
  function [15:0] crc_step;
    input [15:0] c;
    input [ 7:0] b;
    reg   [15:0] acc;
    integer      i  ;
    begin
      acc = c ^ {8'h00, b};
      for (i = 0; i < 8; i = i + 1) begin
        if (acc[0]) acc = (acc >> 1) ^ 16'hA001;
        else acc        = (acc >> 1)           ;
      end
      crc_step = acc;
    end
  endfunction

  function [15:0] frame_crc;
    input [ 7:0] op;
    input [ 7:0] addr;
    input [31:0] value;
    reg   [15:0] c;
    begin
      c = 16'hFFFF;
      c = crc_step(c, SYNC);
      c = crc_step(c, op  );
      c = crc_step(c, addr);
      c = crc_step(c, value[31:24]);
      c = crc_step(c, value[23:16]);
      c = crc_step(c, value[15: 8]);
      c = crc_step(c, value[ 7: 0]);
      frame_crc = c;
    end
  endfunction

  //--------------------------------------------------------------------
  // "PC" side: sending and receiving bytes
  //--------------------------------------------------------------------
  // The stimulus changes on the falling edge. On the rising edge, pc_tx_dv
  // falling lands in the same simulation step the transmitter samples it, and
  // what it sees depends on the order the simulator runs the two blocks:
  // Questa sent the byte and Icarus sent none.
  task pc_send_byte;
    input [7:0] b;
    begin
      // The transmitter only looks at data_valid while idle. If it is still
      // sending the previous byte, this one is dropped without warning and
      // the frame arrives short, which is exactly what the decoder is built
      // to discard, so the symptom is silence rather than an error.
      while (pc_tx_active) @(posedge clk);
      @(negedge clk);
      pc_tx_byte = b;
      pc_tx_dv   = 1'b1;
      @(negedge clk);
      pc_tx_dv   = 1'b0;
      // Then wait for the whole byte to reach the decoder before starting the
      // next. An edge, not a level: waiting on the level would let a
      // data_valid still high from the previous byte count as this one.
      @(posedge DUT.UART_RX_INST.data_valid);
      @(posedge clk);
    end
  endtask

  task pc_send_frame;
    input [ 7:0] op;
    input [ 7:0] addr;
    input [31:0] value;
    reg   [15:0] c;
    begin
      c = frame_crc(op, addr, value);
      pc_send_byte(SYNC        );
      pc_send_byte(op          );
      pc_send_byte(addr        );
      pc_send_byte(value[31:24]);
      pc_send_byte(value[23:16]);
      pc_send_byte(value[15: 8]);
      pc_send_byte(value[ 7: 0]);
      pc_send_byte(c[ 7:0]     );  // low byte first, as in Modbus
      pc_send_byte(c[15:8]     );
    end
  endtask

  // uart_rx leaves received_byte valid just after data_valid falls.
  task pc_get_byte;
    output [7:0] b;
    begin
      @(posedge pc_rx_dv);
      @(negedge pc_rx_dv);
      @(posedge clk);
      b = pc_rx_byte;
    end
  endtask

  // Collect the twelve bytes of a response packet into `got`. Only useful
  // with telemetry stopped, when the response is the only thing leaving the
  // DUT.
  task pc_get_response;
    integer j;
    begin
      for (j = 0; j < 12; j = j + 1) pc_get_byte(got[j]);
    end
  endtask

  // With telemetry running, discard packets until the response appears, and
  // leave it in `got`.
  //
  // The response has priority, but that does not mean it goes out first. The
  // packer reads command_case one cycle after it writes it, so one or two
  // telemetry packets fit between the request crossing domains and the
  // response going out. At about 7700 packets a second that is around
  // 130 us.
  //
  // tele_len -- bytes in a telemetry packet, header included.
  // Look for the register bank response among the packets of
  // telemetry. The length of each skipped packet comes from its own length
  // nibble and not from a parameter: the packets of a row are no longer all
  // the same size, so assuming a fixed length would misalign the reader as
  // soon as the selection mixes signal widths. Same rule the host applies.
  task pc_find_response;
    integer guard;
    integer j;
    reg [7:0] trash;
    begin
      guard  = 0;
      got[1] = 8'h00;
      while (got[1] != 8'h4A && guard < 60) begin
        pc_get_byte(got[0]);
        if (got[0] == 8'hFF) begin
          pc_get_byte(got[1]);
          if (got[1] == 8'h4A) begin
            for (j = 2; j < 12; j = j + 1) pc_get_byte(got[j]);
          end else begin
            // Telemetry: consumed whole so alignment is not lost.
            for (j = 0; j < (got[1] & 8'h0F); j = j + 1) pc_get_byte(trash);
            guard = guard + 1;
          end
        end else guard = guard + 1;
      end
    end
  endtask

  // Check the packet left in `got` against what was expected.
  // Position at the start of a packet with the wanted key and length,
  // skipping whole packets according to their own length nibble. This is the
  // resynchronisation the host does: key 0 is the anchor of a row, and
  // anything that is not that key is discarded whole.
  task pc_wait_key;
    input [7:0] want;
    integer guard;
    integer j;
    reg [7:0] trash;
    begin
      guard  = 0;
      got[1] = 8'h00;
      while (got[1] != want && guard < 60) begin
        pc_get_byte(got[0]);
        if (got[0] == 8'hFF) begin
          pc_get_byte(got[1]);
          if (got[1] != want) begin
            for (j = 0; j < (got[1] & 8'h0F); j = j + 1) pc_get_byte(trash);
            guard = guard + 1;
          end
        end else guard = guard + 1;
      end
    end
  endtask

  task check_response;
    input [511:0] name;
    input [  7:0] op;
    input [  7:0] status;
    input [  7:0] addr;
    input [ 31:0] value;
    reg   [ 15:0] expected;
    reg   [ 15:0] arrived;
    begin
      expected = 16'hFFFF;
      expected = crc_step(expected, 8'hFF  );
      expected = crc_step(expected, 8'h4A  );
      expected = crc_step(expected, op     );
      expected = crc_step(expected, status );
      expected = crc_step(expected, 8'h00  );
      expected = crc_step(expected, addr   );
      expected = crc_step(expected, value[31:24]);
      expected = crc_step(expected, value[23:16]);
      expected = crc_step(expected, value[15: 8]);
      expected = crc_step(expected, value[ 7: 0]);
      arrived  = {got[11], got[10]};   // the low byte arrives first

      check(name, got[0] == 8'hFF && got[1] == 8'h4A &&
                  got[2] == op && got[3] == status &&
                  got[4] == 8'h00 && got[5] == addr &&
                  got[6] == value[31:24] && got[7] == value[23:16] &&
                  got[8] == value[15:8] && got[9] == value[7:0] &&
                  arrived == expected);
      if (got[0] !== 8'hFF || arrived !== expected)
        $display("        recibido: %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h",
                 got[0], got[1], got[2], got[3], got[4], got[5],
                 got[6], got[7], got[8], got[9], got[10], got[11]);
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  communication_subsystem DUT (
    .clk              (clk),
    .loop_clk         (clk_loop),
    .enable           (reset_n),
    .control_config   (control_config),
    .uart_rx_pin      (pc_to_fpga_serial),
    .uart_tx_pin      (fpga_to_pc_serial),
    // Static test data for telemetry
    .adc_channel_1    (12'hAAA), // i_sc
    .adc_channel_2    (12'hBBB), // v_bus
    .adc_channel_3    (12'hCCC), // i_bat
    .adc_channel_4    (12'hDDD), // v_sc
    .adc_channel_5    (12'hEEE), // v_bat
    // Internal control variables, for selectable telemetry
    .s_1_live         (s_1_live),
    .s_2_live         (s_2_live),
    .d_1              (d_1),
    .d_2              (d_2),
    // PWM switches, for the status register
    .pwm_enable       (pwm_enable),
    // Reference outputs
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref),
    // Super-twisting gains
    .lambda_sc_live   (lam_sc_live),
    .alpha_sc_live    (alp_sc_live),
    .lambda_bat_live  (lam_bt_live),
    .alpha_bat_live   (alp_bt_live),
    .lambda_sc        (lambda_sc),
    .alpha_sc         (alpha_sc),
    .lambda_bat       (lambda_bat),
    .alpha_bat        (alpha_bat)
  );

  //--------------------------------------------------------------------
  // Simulated "PC" modules; the baud rate must match the DUT's
  //--------------------------------------------------------------------
  localparam BAUD_CLKS = 54;

  uart_tx #(.CLKS_PER_BIT(BAUD_CLKS)) TX_PC (
    .clk          (clk),
    .data_valid   (pc_tx_dv),
    .byte_to_send (pc_tx_byte),
    .tx_active    (pc_tx_active),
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
  // Clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD/2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Watchdog
  //--------------------------------------------------------------------
  // Almost every wait in this bench is for a byte that has to
  // leave the DUT. Without this the simulation hangs saying nothing; this
  // cuts it short and prints the internal state, which is what is needed to
  // see where it stuck.
  initial begin
    #20_000_000;  // 20 ms, a thousand times the longest test
    $display("*** WATCHDOG: the simulation stopped making progress ***");
    $display("    decodificador: estado=%0d  byte=%0d  crc_rx=%04h  crc_trama=%04h",
             DUT.RX_DECODER_INST.state, DUT.RX_DECODER_INST.byte_idx,
             DUT.RX_DECODER_INST.rx_crc, DUT.RX_DECODER_INST.frame_crc);
    $display("    response: req=%b ack=%b status=%02h value=%08h",
             DUT.resp_req, DUT.resp_ack,
             DUT.RX_DECODER_INST.resp_status, DUT.RX_DECODER_INST.resp_value);
    $display("    empaquetador: caso=%02h len=%0d disparo=%b",
             DUT.KLV_PACKER_INST.command_case, DUT.KLV_PACKER_INST.klv_packet_len_r,
             DUT.KLV_PACKER_INST.send_trigger);
    $display("    transmisor: estado=%0d indice=%0d listo=%b",
             DUT.KLV_TX_INST.state, DUT.KLV_TX_INST.byte_index,
             DUT.KLV_TX_INST.packet_tx_done);
    $display("    control_config=%04h  telem_run=%b  telem_sel=%04h  div=%0d",
             control_config, DUT.telem_run, DUT.telem_sel,
             DUT.TELEMETRY_SEQ_INST.div);
    $display(" Communication subsystem: %0d/%0d PASSED (INCOMPLETE)",
             pass_count, total_tests);
    $finish;
  end

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 3.3: Communication subsystem");
    $display("========================================");

    reset_n = 1'b0;
    pc_tx_dv = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);

    //------------------------------------------------------------------
    // 1. Write the configuration, with the response coming back on the wire
    //------------------------------------------------------------------
    // With the transmission mode at 0 there is no telemetry, so the only
    // leaving the DUT is the response.
    $display("  Writing the control configuration...");
    pc_send_frame(OP_WRITE, REG_CONFIG, 32'h0000008E);
    pc_get_response;
    check_response("response to the configuration write",
                   OP_WRITE, ST_OK, REG_CONFIG, 32'h0000008E);
    repeat (4) @(posedge clk_loop);
    check("control_config reached the control bus", control_config == 16'h008E);

    //------------------------------------------------------------------
    // 2. Read back
    //------------------------------------------------------------------
    pc_send_frame(OP_READ, REG_CONFIG, 32'h00000000);
    pc_get_response;
    check_response("response to the configuration read",
                   OP_READ, ST_OK, REG_CONFIG, 32'h0000008E);

    //------------------------------------------------------------------
    // 3. Referencia: escritura y lectura
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, REG_I_SC_REF, 32'h01800000);
    pc_get_response;
    check_response("response to the i_sc_ref write",
                   OP_WRITE, ST_OK, REG_I_SC_REF, 32'h01800000);
    repeat (4) @(posedge clk_loop);
    check("i_sc_ref reached the control loop", i_sc_ref == 32'h01800000);

    pc_send_frame(OP_READ, REG_I_SC_REF, 32'h00000000);
    pc_get_response;
    check_response("response to the i_sc_ref read",
                   OP_READ, ST_OK, REG_I_SC_REF, 32'h01800000);

    //------------------------------------------------------------------
    // 4. Gain: written, and arriving at the loop
    //------------------------------------------------------------------
    // It crosses on its own toggle, separate from the references', so it is
    // worth watching it arrive over the whole path and not just in the
    // decodificador.
    check("converter 2 lambda starts at 0.01", lambda_sc == 32'h00000029);

    pc_send_frame(OP_WRITE, REG_LAMBDA_SC, 32'h0001FA4);
    pc_get_response;
    check_response("response to the lambda write",
                   OP_WRITE, ST_OK, REG_LAMBDA_SC, 32'h0001FA4);
    repeat (8) @(posedge clk_loop);
    check("lambda reached the control loop", lambda_sc == 32'h0001FA4);
    check("and it did not move the other three", alpha_sc == 32'h00002000 &&
          lambda_bat == 32'h00000029 && alpha_bat == 32'h00002000);

    //------------------------------------------------------------------
    // 5. Gain in use: from the loop to the wire
    //------------------------------------------------------------------
    // It crosses the opposite way to the references, from the loop domain to
    // on its own toggle, so it is worth watching it travel the whole path and
    // not just in the decoder bench.
    lam_sc_live = 32'h00ABCDEF;
    repeat (300) @(posedge clk_loop);

    pc_send_frame(OP_READ, 8'h24, 32'h00000000);
    pc_get_response;
    check_response("the gain in use reaches the wire",
                   OP_READ, ST_OK, 8'h24, 32'h00ABCDEF);

    pc_send_frame(OP_WRITE, 8'h24, 32'h00000000);
    pc_get_response;
    check_response("and it is read only",
                   OP_WRITE, ST_READ_ONLY, 8'h24, 32'h00ABCDEF);

    //------------------------------------------------------------------
    // 6. Status register
    //------------------------------------------------------------------
    // This tests the whole path, not the decoder alone: the switch enters
    // through a top-level pin, crosses into the clk_50 domain, and has to
    // leave on the wire inside a KLV packet with its CRC. The
    // decoder bench already checks the logic; what can fail here is the
    // wiring between modules.
    pwm_enable = 2'b00;
    pc_send_frame(OP_READ, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("with the switches down the status is zero",
                   OP_READ, ST_OK, REG_STATUS, 32'h00000000);

    pwm_enable = 2'b10;
    pc_send_frame(OP_READ, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("the converter 2 switch reaches the wire",
                   OP_READ, ST_OK, REG_STATUS, 32'h00000002);

    pwm_enable = 2'b11;
    pc_send_frame(OP_WRITE, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("the status is read only and answers what it holds",
                   OP_WRITE, ST_READ_ONLY, REG_STATUS, 32'h00000003);

    pwm_enable = 2'b00;

    //------------------------------------------------------------------
    // 7. A non-existent address is rejected, not ignored
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, 8'h55, 32'h000000FF);
    pc_get_response;
    check_response("response to a non-existent address",
                   OP_WRITE, ST_BAD_ADDR, 8'h55, 32'h00000000);
    repeat (4) @(posedge clk_loop);
    check("a non-existent address does not touch the configuration",
          control_config == 16'h008E);

    //------------------------------------------------------------------
    // 8. Noise on the RX line
    //------------------------------------------------------------------
    // The reason for the whole protocol. Each of these bytes was a command:
    // 0x01 pedia i_sc, 0x00 detenia la transmision, 0x0B empezaba a escribir
    // the bus reference with whatever followed.
    $display("  Injecting noise on the RX line...");
    pc_send_byte(8'h01); pc_send_byte(8'h00); pc_send_byte(8'h0B);
    pc_send_byte(8'h07); pc_send_byte(8'h1F); pc_send_byte(8'h04);
    pc_send_byte(8'h0F); pc_send_byte(8'h03);
    repeat (8) @(posedge clk_loop);
    check("the noise did not change the configuration", control_config == 16'h008E);
    check("the noise did not change the reference", i_sc_ref == 32'h01800000);
    check("the noise did not start telemetry", pc_rx_dv == 1'b0);

    //------------------------------------------------------------------
    // 9. Numbered gain telemetry follows hardware tags, not register order.
    //------------------------------------------------------------------
    lam_sc_live = 32'h11112222;
    alp_sc_live = 32'h33334444;
    lam_bt_live = 32'h55556666;
    alp_bt_live = 32'h77778888;
    pc_send_frame(OP_READ, 8'h71, 32'd0);
    pc_get_response;
    check_response("wire mapping version is 3", OP_READ, ST_OK, 8'h71, 32'd3);
    pc_send_frame(OP_WRITE, REG_TELEM_SEL, 32'h000000D8);
    pc_find_response;
    pc_send_frame(OP_WRITE, REG_STREAM, 32'd1);
    pc_find_response;
    pc_wait_key(8'h08); // alpha_1, lambda_1: four words
    for (k = 2; k < 10; k = k + 1) pc_get_byte(got[k]);
    check("telemetry gain 1 is battery alpha then lambda",
          {got[2],got[3],got[4],got[5],got[6],got[7],got[8],got[9]} ==
          64'h7777888855556666);
    for (k = 0; k < 10; k = k + 1) pc_get_byte(got[k]);
    check("telemetry gain 2 is SC alpha then lambda",
          got[0] == 8'hFF && got[1] == 8'h18 &&
          {got[2],got[3],got[4],got[5],got[6],got[7],got[8],got[9]} ==
          64'h3333444411112222);
    pc_send_frame(OP_WRITE, REG_STREAM, 32'd0);
    pc_find_response;
    repeat (200) @(posedge clk_loop);

    //------------------------------------------------------------------
    // 9a. Telemetry: a single signal
    //------------------------------------------------------------------
    // Two writes: what is wanted (0x02) and start (0x01). The order matters,
    // since a running telemetry rejects the selection, and it is the one used
    // by
    // the host.
    $display("  Starting telemetry for i_sc alone...");
    pc_send_frame(OP_WRITE, REG_TELEM_SEL, 32'd4);   // indice canonico 2
    pc_find_response;
    check_response("response to the selection",
                   OP_WRITE, ST_OK, REG_TELEM_SEL, 32'd4);

    pc_send_frame(OP_READ, REG_TELEM_DIV, 32'd0);
    pc_find_response;
    check_response("one signal gives divider 20",
                   OP_READ, ST_OK, REG_TELEM_DIV, 32'd20);

    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000001);

    // The run bit is applied as soon as the frame is verified, and the
    // response takes
    // a little longer to cross domains, so telemetry is already
    // already going out when it appears. It is searched for among the packets.
    pc_find_response;
    check_response("response to the run bit",
                   OP_WRITE, ST_OK, REG_STREAM, 32'h00000001);

    // A single signal fits in one packet: key 12, two value bytes. The ADC is
    // 12 bits, so the sample's high nibble is zero. The response ended on a
    // packet boundary, so the next byte
    // is a header.
    for (k = 0; k < 4; k = k + 1) pc_get_byte(got[k]);
    check("telemetry: header 0xFF", got[0] == 8'hFF);
    check("telemetry: key 0, two bytes (0x02)", got[1] == 8'h02);
    check("telemetry: high sample byte 0x0A", got[2] == 8'h0A);
    check("telemetry: low sample byte 0xAA", got[3] == 8'hAA);

    // A second packet, to see the stream sustain itself.
    for (k = 0; k < 4; k = k + 1) pc_get_byte(got[k]);
    check("telemetry keeps flowing",
          got[0] == 8'hFF && got[1] == 8'h02 &&
          got[2] == 8'h0A && got[3] == 8'hAA);

    //------------------------------------------------------------------
    // 9b. A row that does not fit in one packet
    //------------------------------------------------------------------
    // Five signals of different widths, to see a row spread over
    // paquetes con claves consecutivas. Indices canonicos: s_1 (0), s_2 (1),
    // i_sc (2), v_bus (8) y d_1 (11) -> mascara 0x907, siete palabras.
    //
    // The greedy plan lays them out as:
    //   paquete 0, clave 0: s_1 + s_2 + i_sc -> cinco palabras, 10 bytes
    //   paquete 1, clave 1: v_bus + d_1      -> dos palabras,    4 bytes
    //
    // What is checked is that both 32-bit surfaces go out whole and that the
    // row continues in the next packet with the key it should have.
    $display("  A row spread over two packets...");
    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    pc_find_response;
    check_response("telemetry stops before being reconfigured",
                   OP_WRITE, ST_OK, REG_STREAM, 32'd0);
    repeat (200) @(posedge clk_loop);
    pc_send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000907);
    pc_find_response;
    check_response("the mixed selection is accepted",
                   OP_WRITE, ST_OK, REG_TELEM_SEL, 32'h00000907);

    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    pc_find_response;

    // Look for the start of a row: key 0 is the anchor of
    // resynchronisation, the same as on the host side.
    pc_wait_key(8'h0A);
    check("row packet 0: key 0, five words", got[1] == 8'h0A);
    for (k = 2; k < 12; k = k + 1) pc_get_byte(got[k]);
    check("packet 0: s_1 whole, not split",
          got[2] == 8'h11 && got[3] == 8'h11 &&
          got[4] == 8'h22 && got[5] == 8'h22);
    check("packet 0: s_2 whole, not split",
          got[6] == 8'h33 && got[7] == 8'h33 &&
          got[8] == 8'h44 && got[9] == 8'h44);
    check("packet 0: i_sc closes the packet",
          got[10] == 8'h0A && got[11] == 8'hAA);

    for (k = 0; k < 6; k = k + 1) pc_get_byte(got[k]);
    check("row packet 1: header and key 1, four bytes",
          got[0] == 8'hFF && got[1] == 8'h14);
    check("packet 1: v_bus and d_1",
          got[2] == 8'h0B && got[3] == 8'hBB &&
          got[4] == 8'h01 && got[5] == 8'h23);

    //------------------------------------------------------------------
    // 10. A response in the middle of telemetry
    //------------------------------------------------------------------
    // It is interleaved between two packets, not inside one: the packer only
    // chooses what to build when the transmitter is free.
    $display("  Asking while telemetry is running...");
    pc_send_frame(OP_READ, REG_CONFIG, 32'h00000000);

    pc_find_response;
    check_response("response delivered in the middle of telemetry",
                   OP_READ, ST_OK, REG_CONFIG, 32'h0000008E);

    //------------------------------------------------------------------
    // 11. Stop telemetry
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    repeat (200) @(posedge clk_loop);
    check("telemetry halts", DUT.telem_run == 1'b0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Communication subsystem: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
