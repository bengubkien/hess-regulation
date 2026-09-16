// Checks the command decoder and the control register bank.
//
// The CRC is computed by the testbench with a function written here, not with
// the module under test. The fixed vectors below are the same ones in
// hess-gui/gui/serial_protocol/framing.py, so the two implementations stay
// tied together.

`timescale 1 ns / 1 ns

module tb_uart_rx_decoder ();

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;    // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000;  // 5 us (200 kHz)

  //--------------------------------------------------------------------
  // Protocol constants, the same as the DUT's
  //--------------------------------------------------------------------
  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;
  localparam [7:0] ST_BAD_ADDR  = 8'h01;
  localparam [7:0] ST_BUSY      = 8'h05;
  localparam [7:0] ST_READ_ONLY = 8'h02;
  localparam [7:0] ST_BAD_OP    = 8'h03;
  localparam [7:0] ST_RANGE     = 8'h04;

  localparam [7:0] REG_CONFIG    = 8'h00;
  localparam [7:0] REG_STREAM    = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_TELEM_DRP = 8'h04;
  localparam [7:0] REG_I_SC_REF  = 8'h10;
  localparam [7:0] REG_I_BAT_REF = 8'h11;
  localparam [7:0] REG_V_SC_REF  = 8'h12;
  localparam [7:0] REG_V_BUS_REF = 8'h13;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_ALPHA_SC  = 8'h21;
  localparam [7:0] REG_LAMBDA_BT = 8'h22;
  localparam [7:0] REG_ALPHA_BT  = 8'h23;
  localparam [7:0] REG_STATUS    = 8'h70;

  // Power-up gains, the same ones the DUT carries as parameters. These must
  // follow GAIN_LAMBDA_RST and GAIN_ALPHA_RST in uart_rx_decoder.v.
  localparam [31:0] LAMBDA_RST = 32'h00000029;  // 0.01 in En12
  localparam [31:0] ALPHA_RST  = 32'h00002000;  // 2.0  in En12

  //--------------------------------------------------------------------
  // DUT signals
  //--------------------------------------------------------------------
  reg         clk_50       ;
  reg         clk_loop     ;
  reg         reset_n      ;
  reg         data_valid   ;
  reg  [ 7:0] received_byte;
  reg         resp_ack     ;
  reg  [ 1:0] pwm_enable   ;
  reg  [31:0] lam_sc_live  ;
  reg  [31:0] alp_sc_live  ;
  reg  [31:0] lam_bt_live  ;
  reg  [31:0] alp_bt_live  ;

  reg  [15:0] telem_drops   ;

  wire        telem_run     ;
  wire [12:0] telem_sel     ;
  wire [95:0] resp_packet   ;
  wire        resp_req      ;
  wire [15:0] control_config;
  wire [31:0] i_sc_ref      ;
  wire [31:0] i_bat_ref     ;
  wire [31:0] v_sc_ref      ;
  wire [31:0] v_bus_ref     ;
  wire [31:0] lambda_sc     ;
  wire [31:0] alpha_sc      ;
  wire [31:0] lambda_bat    ;
  wire [31:0] alpha_bat     ;

  //--------------------------------------------------------------------
  // Test harness
  //--------------------------------------------------------------------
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
  // CRC-16/MODBUS, computed here and not with the module under test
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
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      c         = 16'hFFFF        ;
      c         = crc_step(c, SYNC);
      c         = crc_step(c, op  );
      c         = crc_step(c, addr);
      c         = crc_step(c, value[31:24]);
      c         = crc_step(c, value[23:16]);
      c         = crc_step(c, value[15: 8]);
      c         = crc_step(c, value[ 7: 0]);
      frame_crc = c;
    end
  endfunction

  // The response packet CRC, over the ten bytes before it.
  function [15:0] response_crc;
    input [ 7:0] op    ;
    input [ 7:0] status;
    input [ 7:0] addr  ;
    input [31:0] value ;
    reg   [15:0] c     ;
    begin
      c = 16'hFFFF;
      c = crc_step(c, 8'hFF);
      c = crc_step(c, 8'h4A);
      c = crc_step(c, op    );
      c = crc_step(c, status);
      c = crc_step(c, 8'h00 );
      c = crc_step(c, addr  );
      c = crc_step(c, value[31:24]);
      c = crc_step(c, value[23:16]);
      c = crc_step(c, value[15: 8]);
      c = crc_step(c, value[ 7: 0]);
      response_crc = c;
    end
  endfunction

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  uart_rx_decoder DUT (
      .clk           (clk_loop      ),
      .clk_50        (clk_50        ),
      .reset_n       (reset_n       ),
      .data_valid    (data_valid    ),
      .received_byte (received_byte ),
      .resp_ack      (resp_ack      ),
      .pwm_enable    (pwm_enable    ),
      .lambda_sc_live (lam_sc_live  ),
      .alpha_sc_live  (alp_sc_live  ),
      .lambda_bat_live(lam_bt_live  ),
      .alpha_bat_live (alp_bt_live  ),
      .telem_drops   (telem_drops   ),
      .telem_run     (telem_run     ),
      .telem_sel     (telem_sel     ),
      .resp_packet   (resp_packet   ),
      .resp_req      (resp_req      ),
      .control_config(control_config),
      .i_sc_ref      (i_sc_ref      ),
      .i_bat_ref     (i_bat_ref     ),
      .v_sc_ref      (v_sc_ref      ),
      .v_bus_ref     (v_bus_ref     ),
      .lambda_sc     (lambda_sc     ),
      .alpha_sc      (alpha_sc      ),
      .lambda_bat    (lambda_bat    ),
      .alpha_bat     (alpha_bat     )
  );

  //--------------------------------------------------------------------
  // Relojes
  //--------------------------------------------------------------------
  initial clk_50 = 1'b0;
  always #(CLK_50MHz_PERIOD / 2) clk_50 = ~clk_50;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD / 2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Packer emulation
  //--------------------------------------------------------------------
  // Takes the response and acknowledges it, which is all klv_packer owes the
  // decoder. The handshake is four-phase, so the acknowledgement only falls
  // once the request does.
  reg [95:0] captured       = 96'b0;
  reg        captured_valid = 1'b0 ;

  initial resp_ack   = 1'b0;
  initial pwm_enable  = 2'b00;
  initial telem_drops = 16'd0;
  initial lam_sc_live = LAMBDA_RST;
  initial alp_sc_live = ALPHA_RST ;
  initial lam_bt_live = LAMBDA_RST;
  initial alp_bt_live = ALPHA_RST ;

  always @(posedge clk_loop) begin
    if (resp_req && !resp_ack) begin
      captured       <= resp_packet;
      captured_valid <= 1'b1       ;
      resp_ack       <= 1'b1       ;
    end else if (!resp_req) begin
      resp_ack <= 1'b0;
    end
  end

  //--------------------------------------------------------------------
  // Stimulus
  //--------------------------------------------------------------------
  // uart_rx holds data_valid high for one cycle. The stimulus changes on the
  // falling edge so it is steady when the DUT samples it.
  task send_byte;
    input [7:0] b;
    begin
      @(negedge clk_50);
      received_byte = b   ;
      data_valid    = 1'b1;
      @(negedge clk_50);
      data_valid = 1'b0;
      repeat (5) @(negedge clk_50);
    end
  endtask

  // Wait for the decoder to deliver a response, or give up.
  task wait_response;
    integer guard;
    begin
      guard = 0;
      while (!captured_valid && guard < 40) begin
        @(posedge clk_loop);
        guard = guard + 1;
      end
      @(posedge clk_loop);  // let the handshake close
      @(posedge clk_loop);
    end
  endtask

  // A whole frame with a correct CRC, then wait for the response. The host
  // does the same: send and wait, one transaction at a time.
  task send_frame;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      captured_valid = 1'b0;
      c              = frame_crc(op, addr, value);
      send_byte(SYNC        );
      send_byte(op          );
      send_byte(addr        );
      send_byte(value[31:24]);
      send_byte(value[23:16]);
      send_byte(value[15: 8]);
      send_byte(value[ 7: 0]);
      send_byte(c[ 7:0]     );  // CRC, byte bajo primero
      send_byte(c[15:8]     );
      wait_response;
    end
  endtask

  // The same, but with the CRC deliberately broken.
  task send_bad_frame;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      captured_valid = 1'b0;
      c              = frame_crc(op, addr, value) ^ 16'h0001;
      send_byte(SYNC        );
      send_byte(op          );
      send_byte(addr        );
      send_byte(value[31:24]);
      send_byte(value[23:16]);
      send_byte(value[15: 8]);
      send_byte(value[ 7: 0]);
      send_byte(c[ 7:0]     );
      send_byte(c[15:8]     );
      repeat (4) @(posedge clk_loop);
    end
  endtask

  // Wait for the domain crossing to apply what was written.
  task wait_apply;
    begin
      repeat (4) @(posedge clk_loop);
    end
  endtask

  //--------------------------------------------------------------------
  // Response packet fields
  //--------------------------------------------------------------------
  wire [ 7:0] resp_hdr    = captured[95:88];
  wire [ 7:0] resp_keylen = captured[87:80];
  wire [ 7:0] resp_op     = captured[79:72];
  wire [ 7:0] resp_status = captured[71:64];
  wire [ 7:0] resp_addr_h = captured[63:56];
  wire [ 7:0] resp_addr   = captured[55:48];
  wire [31:0] resp_value  = captured[47:16];
  wire [15:0] resp_crc_rx = {captured[7:0], captured[15:8]};  // llega bajo primero

  //--------------------------------------------------------------------
  // Test sequence
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1: Command frame receiver");
    $display("========================================");

    data_valid    = 1'b0;
    received_byte = 8'b0;
    reset_n       = 1'b0;
    repeat (10) @(posedge clk_50);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);

    //------------------------------------------------------------------
    // 0. The bench's CRC against the framing.py vectors
    //------------------------------------------------------------------
    check("vector AA 01 00 00 00 00 04 -> 0x1811",
          frame_crc(8'h01, 8'h00, 32'h00000004) == 16'h1811);
    check("vector AA 02 13 00 00 00 00 -> 0x2B95",
          frame_crc(8'h02, 8'h13, 32'h00000000) == 16'h2B95);
    check("vector AA 01 13 01 80 00 00 -> 0x0C95",
          frame_crc(8'h01, 8'h13, 32'h01800000) == 16'h0C95);
    check("response vector -> 0x98CA",
          response_crc(8'h01, 8'h00, 8'h00, 32'h00000004) == 16'h98CA);

    //------------------------------------------------------------------
    // 1. Initial state
    //------------------------------------------------------------------
    check("control_config starts at zero", control_config == 16'h0000);
    check("telemetry starts stopped", telem_run == 1'b0);
    check("the selection starts empty",   telem_sel == 13'b0);

    //------------------------------------------------------------------
    // 2. Write the configuration word
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000008E);
    wait_apply;
    check("a write gets a response", captured_valid == 1'b1);
    check("control_config takes the written value", control_config == 16'h008E);
    check("the response carries the KLV header", resp_hdr == 8'hFF);
    check("the response is key 4, length 10", resp_keylen == 8'h4A);
    check("the response echoes the operation", resp_op == OP_WRITE);
    check("the response says OK", resp_status == ST_OK);
    check("the high address byte is zero", resp_addr_h == 8'h00);
    check("the response echoes the address", resp_addr == REG_CONFIG);
    check("the response carries the applied value", resp_value == 32'h0000008E);
    check("the response CRC is correct",
          resp_crc_rx == response_crc(OP_WRITE, ST_OK, REG_CONFIG, 32'h0000008E));

    //------------------------------------------------------------------
    // 3. Read the configuration back
    //------------------------------------------------------------------
    send_frame(OP_READ, REG_CONFIG, 32'h00000000);
    check("a read returns what was written", resp_value == 32'h0000008E);
    check("the read answers OK", resp_status == ST_OK);
    check("the read echoes its operation", resp_op == OP_READ);

    //------------------------------------------------------------------
    // 4. The configuration is masked to sixteen bits, and says so
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_CONFIG, 32'hDEADBEEF);
    wait_apply;
    check("only the low sixteen bits reach the control",
          control_config == 16'hBEEF);
    check("the response reports the masked value",
          resp_value == 32'h0000BEEF);

    // The high byte is as real as the low one. No controller reads bits 8-15
    // yet, but the register stores and returns them: that is the
    // difference between a free bit and a bit that does not exist.
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000100);
    wait_apply;
    check("a bit in the high byte is stored", control_config == 16'h0100);
    check("and it comes back in the response", resp_value == 32'h00000100);

    // Left at a known value for the rest of the test.
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000002);
    wait_apply;
    check("control_config can be written again", control_config == 16'h0002);

    //------------------------------------------------------------------
    // 5. Telemetry: run, selection and divider
    //------------------------------------------------------------------
    // The selection is written first and the run bit second, the order the
    // host uses: with telemetry running the selection is rejected, for good
    // reasons (see below).
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00001FFF);
    wait_apply;
    check("the full selection is applied", telem_sel == 13'h1FFF);
    check("the selection answers OK", resp_status == ST_OK);
    check("the response carries the written selection", resp_value == 32'h00001FFF);

    // Thirteen bits and no more: anything else is masked and echoed
    // masked, so a selection that does not fit comes back visibly changed
    // rather than silently trimmed.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'hFFFFFFFF);
    wait_apply;
    check("the selection is masked to thirteen bits", telem_sel == 13'h1FFF);
    check("and the masked value is echoed", resp_value == 32'h00001FFF);

    // The divider comes from the selection, not from the host.
    send_frame(OP_READ, REG_TELEM_DIV, 32'h00000000);
    check("all thirteen signals give divider 194", resp_value == 32'd194);

    send_frame(OP_WRITE, REG_TELEM_DIV, 32'd50);
    check("the divider cannot be written", resp_status == ST_READ_ONLY);
    check("and it is still the selection that dictates it", resp_value == 32'd194);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    check("telemetry starts", resp_status == ST_OK);
    wait_apply;
    check("the run bit reaches the loop domain", telem_run == 1'b1);

    // With telemetry running the selection is frozen: changing it midway
    // would give the host rows of two different lengths with
    // no way to notice. It has to be stopped first.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000001);
    check("the selection is rejected while running", resp_status == ST_BUSY);
    check("and nothing changes", telem_sel == 13'h1FFF);
    check("the response carries the current selection", resp_value == 32'h00001FFF);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000002);
    check("a value greater than 1 is rejected", resp_status == ST_RANGE);
    check("the response carries the run bit that stuck", resp_value == 32'h00000001);

    send_frame(OP_READ, REG_STREAM, 32'h00000000);
    check("the run bit can be read", resp_value == 32'h00000001);

    // Stopped, the selection can be written again.
    send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    wait_apply;
    check("telemetry stops", telem_run == 1'b0);
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000104);
    wait_apply;
    check("stopped, the selection can be written again", telem_sel == 13'h104);
    send_frame(OP_READ, REG_TELEM_DIV, 32'h00000000);
    check("two ADC signals give divider 28", resp_value == 32'd28);

    // The dropped-row counter crosses from the loop domain.
    telem_drops = 16'd7;
    repeat (600) @(posedge clk_loop);   // the crossing is sampled every 1 ms
    send_frame(OP_READ, REG_TELEM_DRP, 32'h00000000);
    check("the dropped-row counter can be read", resp_value == 32'd7);
    send_frame(OP_WRITE, REG_TELEM_DRP, 32'd0);
    check("the dropped-row counter cannot be written", resp_status == ST_READ_ONLY);

    // Leave the full selection in place for the tests that follow.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00001FFF);
    wait_apply;

    //------------------------------------------------------------------
    // 6. Referencias
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_I_SC_REF, 32'h12345678);
    wait_apply;
    check("i_sc_ref is applied", i_sc_ref == 32'h12345678);
    check("the response carries the written reference", resp_value == 32'h12345678);

    send_frame(OP_READ, REG_I_SC_REF, 32'h00000000);
    check("i_sc_ref can be read", resp_value == 32'h12345678);

    send_frame(OP_WRITE, REG_I_BAT_REF, 32'hFFFFFF00);
    wait_apply;
    check("i_bat_ref accepts a negative value", i_bat_ref == 32'hFFFFFF00);

    send_frame(OP_WRITE, REG_V_SC_REF, 32'h00C00000);
    wait_apply;
    check("v_sc_ref is applied", v_sc_ref == 32'h00C00000);

    //------------------------------------------------------------------
    // 7. Bus reference ramp
    //------------------------------------------------------------------
    // It rate-limits this reference and no
    // another: the protocol rewrite was not meant to touch it.
    // The ramp step is 0.001 in Q12.20, about 1049 per loop cycle. A small
    // target (0x00080000, half a volt) is used so the ramp finishes in about
    // 500 cycles instead of 10000: what is checked is that it does not jump
    // and that it arrives, and neither depends on the distance.
    send_frame(OP_WRITE, REG_V_BUS_REF, 32'h00080000);
    check("reading the bus returns the target, not the ramp",
          resp_value == 32'h00080000);
    repeat (5) @(posedge clk_loop);
    check("v_bus_ref does not jump immediately", v_bus_ref < 32'h00080000);
    repeat (250) @(posedge clk_loop);
    check("v_bus_ref esta a medio camino",
          v_bus_ref > 32'h00020000 && v_bus_ref < 32'h00070000);
    repeat (400) @(posedge clk_loop);
    check("v_bus_ref reached its target", v_bus_ref == 32'h00080000);

    //------------------------------------------------------------------
    // 8. Direcciones retiradas
    //------------------------------------------------------------------
    // Three identification registers used to exist and no longer do:
    // protocol (0x70), the capabilities (0x72) and the build
    // 0x70 was reused for the status and is tested below; the other two must
    // be rejected like any address
    // unknown address, and not answer something out of habit.
    //
    // The build register went because it was a hand-maintained number nobody
    // kept current, and a stale number misleads more than a missing address
    // informs.
    send_frame(OP_READ, 8'h71, 32'h00000000);
    check("the build identifier is no longer an address",
          resp_status == ST_BAD_ADDR);

    send_frame(OP_READ, 8'h72, 32'h00000000);
    check("the capabilities register is no longer an address",
          resp_status == ST_BAD_ADDR);

    //------------------------------------------------------------------
    // 9. Super-twisting gains
    //------------------------------------------------------------------
    // What is checked here is that the gains can be written,
    // that they start on the undecoupled set, and that a negative gain is
    // rejected: in the super-twisting both are positive by
    // construction, and with the sign flipped the control pushes the wrong
    // wrong way off the sliding surface.
    check("converter 1 lambda starts at GAIN_LAMBDA_RST", lambda_sc == LAMBDA_RST);
    check("converter 1 alpha starts at GAIN_ALPHA_RST",  alpha_sc  == ALPHA_RST );
    check("converter 2 lambda starts at GAIN_LAMBDA_RST", lambda_bat == LAMBDA_RST);
    check("converter 2 alpha starts at GAIN_ALPHA_RST",  alpha_bat  == ALPHA_RST );

    // The four values of the decoupled set, one per register, which also
    // checks that no two addresses are wired to the same destination.
    send_frame(OP_WRITE, REG_LAMBDA_SC, 32'h0001FA4);
    check("converter 1 lambda is accepted", resp_status == ST_OK);
    send_frame(OP_WRITE, REG_ALPHA_SC, 32'h00278D0);
    send_frame(OP_WRITE, REG_LAMBDA_BT, 32'h0000A60);
    send_frame(OP_WRITE, REG_ALPHA_BT, 32'h00067C2);
    wait_apply;

    check("converter 1 lambda reached the control", lambda_sc  == 32'h0001FA4);
    check("converter 1 alpha reached the control",  alpha_sc   == 32'h00278D0);
    check("converter 2 lambda reached the control", lambda_bat == 32'h0000A60);
    check("converter 2 alpha reached the control",  alpha_bat  == 32'h00067C2);

    send_frame(OP_READ, REG_ALPHA_SC, 32'h00000000);
    check("a gain reads back", resp_value == 32'h00278D0);

    // Negative: rejected, and what is echoed is what stayed, not what was asked.
    send_frame(OP_WRITE, REG_LAMBDA_SC, 32'hFFFFF800);
    check("a negative gain is rejected", resp_status == ST_RANGE);
    check("and the response carries the one still in force",
          resp_value == 32'h0001FA4);
    wait_apply;
    check("a negative gain does not reach the control", lambda_sc == 32'h0001FA4);

    //------------------------------------------------------------------
    // 10. Gains in use
    //------------------------------------------------------------------
    // 0x20 is what was asked for; 0x24 is what is happening. With the
    // adaptive law off they agree; with it on, 0x20 is stored without effect
    // while 0x24 follows the law. This checks they really are two separate
    // things: the loop value is moved without touching any register, and only
    // 0x24 reflects it.
    //
    // The values are deliberately different from the ones left in 0x20-0x23:
    // if both addresses were wired to the same register, equal values would
    // let the test pass while saying nothing.
    lam_sc_live = 32'h00111111;
    alp_sc_live = 32'h00222222;
    lam_bt_live = 32'h00333333;
    alp_bt_live = 32'h00444444;
    // The monitor toggle crosses every 256 loop cycles, plus the two
    // flip-flops on the far side.
    repeat (300) @(posedge clk_loop);

    send_frame(OP_READ, 8'h24, 32'h00000000);
    check("converter 1 lambda in use has a register",
          resp_status == ST_OK);
    check("and it carries what the loop is using", resp_value == 32'h00111111);

    send_frame(OP_READ, 8'h25, 32'h00000000);
    check("converter 1 alpha in use", resp_value == 32'h00222222);
    send_frame(OP_READ, 8'h26, 32'h00000000);
    check("converter 2 lambda in use", resp_value == 32'h00333333);
    send_frame(OP_READ, 8'h27, 32'h00000000);
    check("converter 2 alpha in use", resp_value == 32'h00444444);

    // The setpoint did not move: they are two different things, not two names
    // for one. 0x20 was left at 0x0001FA4 by the previous section.
    send_frame(OP_READ, REG_LAMBDA_SC, 32'h00000000);
    check("the 0x20 setpoint stayed where it was",
          resp_value == 32'h0001FA4);

    // And what the control is using cannot be written.
    send_frame(OP_WRITE, 8'h24, 32'h00000001);
    check("the gains in use are read only",
          resp_status == ST_READ_ONLY);
    check("and a write does not change what they report",
          resp_value == 32'h00111111);

    // And they follow the loop when it moves, which is what they exist for.
    lam_sc_live = 32'h00555555;
    repeat (300) @(posedge clk_loop);
    send_frame(OP_READ, 8'h24, 32'h00000000);
    check("they follow the loop when the gain moves on its own",
          resp_value == 32'h00555555);

    //------------------------------------------------------------------
    // 11. Status register
    //------------------------------------------------------------------
    // Reflects the PWM switches. The host uses it to prevent a surface change
    // while the converters are switching. Between changing a switch and
    // reading it, the two synchroniser flip-flops need time; the
    // the frame's own round trip is already thousands of cycles, so this is
    // ample.
    pwm_enable = 2'b00;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("there is a status register", resp_status == ST_OK);
    check("with both switches down the status is zero", resp_value == 32'h00000000);

    pwm_enable = 2'b01;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("the converter 1 switch appears in bit 0",
          resp_value == 32'h00000001);

    pwm_enable = 2'b10;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("the converter 2 switch appears in bit 1",
          resp_value == 32'h00000002);

    pwm_enable = 2'b11;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("both switches up give both bits", resp_value == 32'h00000003);
    check("and the rest of the word stays zero", resp_value[31:2] == 30'b0);

    // Read only: the board does not let the host invent the state of a
    // physical switch.
    send_frame(OP_WRITE, REG_STATUS, 32'h00000000);
    check("the status cannot be written", resp_status == ST_READ_ONLY);
    check("and a write does not change what it reports", resp_value == 32'h00000003);

    pwm_enable = 2'b00;

    //------------------------------------------------------------------
    // 12. Rechazos
    //------------------------------------------------------------------
    send_frame(OP_WRITE, 8'h55, 32'h000000FF);
    check("an unknown address is rejected", resp_status == ST_BAD_ADDR);
    check("and it does not touch register 0", control_config == 16'h0002);

    send_frame(OP_READ, 8'h55, 32'h00000000);
    check("reading an unknown address is rejected too",
          resp_status == ST_BAD_ADDR);

    send_frame(8'h7F, REG_CONFIG, 32'h00000000);
    check("an unknown operation is rejected", resp_status == ST_BAD_OP);
    check("and it does not touch register 0 either", control_config == 16'h0002);

    //------------------------------------------------------------------
    // 13. Bad CRC: not applied, not answered
    //------------------------------------------------------------------
    send_bad_frame(OP_WRITE, REG_CONFIG, 32'h000000FF);
    wait_apply;
    check("a frame with a bad CRC is not applied", control_config == 16'h0002);
    check("a frame with a bad CRC gets no response", captured_valid == 1'b0);

    // And the next good frame does work, i.e. the FSM did not lock up.
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000000A);
    wait_apply;
    check("the FSM recovers from a bad CRC", control_config == 16'h000A);

    //------------------------------------------------------------------
    // 14. Noise on the RX line
    //------------------------------------------------------------------
    // The reason for all of this. Under the old protocol each of these bytes
    // was a command: 0x00 stopped transmission, 0x07 started it, 0x0B began
    // writing the bus reference with whatever followed.
    captured_valid = 1'b0;   // the earlier legitimate response does not count
    send_byte(8'h00); send_byte(8'h07); send_byte(8'h0B); send_byte(8'h1F);
    send_byte(8'h04); send_byte(8'h0F); send_byte(8'h03); send_byte(8'hFF);
    wait_apply;
    check("the noise does not change the selection", telem_sel == 13'h1FFF);
    check("the noise does not change the configuration", control_config == 16'h000A);
    check("the noise does not change the references", i_sc_ref == 32'h12345678);
    check("the noise generates no responses", captured_valid == 1'b0);

    // A stray sync byte followed by rubbish does not either.
    captured_valid = 1'b0;
    send_byte(SYNC); send_byte(8'h01); send_byte(8'h00);
    send_byte(8'h00); send_byte(8'h00); send_byte(8'h00);
    send_byte(8'hFF); send_byte(8'h00); send_byte(8'h00);
    wait_apply;
    check("a sync byte with a made-up CRC is not applied",
          control_config == 16'h000A);
    check("a sync byte with a made-up CRC gets no response",
          captured_valid == 1'b0);

    // And after all that a legitimate frame still works.
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000000C);
    wait_apply;
    check("a valid frame after the noise is applied",
          control_config == 16'h000C);

    //------------------------------------------------------------------
    // 15. Trama truncada
    //------------------------------------------------------------------
    // Six bytes are cut short and the 100 ms timeout is allowed to run.
    captured_valid = 1'b0;
    send_byte(SYNC); send_byte(OP_WRITE); send_byte(REG_CONFIG);
    send_byte(8'h00); send_byte(8'h00); send_byte(8'h00);
    repeat (6000) @(posedge clk_50);   // 120 us: not enough to hit the timeout
    check("a half frame is not applied yet", control_config == 16'h000C);
    #101_000_000;                      // 101 ms: now it does
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000011);
    wait_apply;
    check("the FSM recovers from a truncated frame",
          control_config == 16'h0011);

    //------------------------------------------------------------------
    // 16. Reset
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (4) @(posedge clk_loop);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);
    check("control_config clears on reset", control_config == 16'h0000);
    check("telemetry stops on reset", telem_run == 1'b0);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    wait_apply;
    check("the FSM is still alive after the reset", telem_run == 1'b1);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" RX DECODER: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FAILED ***", fail_count);
    else $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
