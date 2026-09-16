// Checks the telemetry sequencer: that a row is frozen on one edge, handed out
// as successive packets, and that a tick arriving while the previous row is
// still going out is counted as a drop rather than queued.

`timescale 1ns / 1ps

module tb_telemetry_sequencer;

  // Loop clock: 250 kHz.
  parameter CLK_PERIOD = 4000;

  localparam integer SIG_S_1   =  0;
  localparam integer SIG_S_2   =  1;
  localparam integer SIG_I_SC  =  2;
  localparam integer SIG_A_1   =  3;
  localparam integer SIG_L_1   =  4;
  localparam integer SIG_I_BAT =  5;
  localparam integer SIG_A_2   =  6;
  localparam integer SIG_L_2   =  7;
  localparam integer SIG_V_BUS =  8;
  localparam integer SIG_V_SC  =  9;
  localparam integer SIG_V_BAT = 10;
  localparam integer SIG_D_1   = 11;
  localparam integer SIG_D_2   = 12;

  reg         clk;
  reg         reset_n;
  reg         enable;
  reg  [12:0] sel;
  reg         take;

  reg signed [31:0] s_1, s_2, alpha_1, lambda_1, alpha_2, lambda_2;
  reg        [15:0] i_sc, i_bat, v_bus, v_sc, v_bat, d_1, d_2;

  wire [95:0] chunk_packet;
  wire [ 7:0] chunk_len;
  wire        chunk_valid;
  wire [ 7:0] div;
  wire [15:0] drops;

  telemetry_sequencer DUT (
      .clk         (clk         ),
      .reset_n     (reset_n     ),
      .enable      (enable      ),
      .sel         (sel         ),
      .take        (take        ),
      .s_1         (s_1         ),
      .s_2         (s_2         ),
      .i_sc        (i_sc        ),
      .alpha_1     (alpha_1     ),
      .lambda_1    (lambda_1    ),
      .i_bat       (i_bat       ),
      .alpha_2     (alpha_2     ),
      .lambda_2    (lambda_2    ),
      .v_bus       (v_bus       ),
      .v_sc        (v_sc        ),
      .v_bat       (v_bat       ),
      .d_1         (d_1         ),
      .d_2         (d_2         ),
      .chunk_packet(chunk_packet),
      .chunk_len   (chunk_len   ),
      .chunk_valid (chunk_valid ),
      .div         (div         ),
      .drops       (drops       )
  );

  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Infraestructura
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

  // The last thing the sequencer offered, captured before acknowledging it.
  reg [95:0] got_packet;
  reg [ 7:0] got_len;

  integer t_first, t_second, cycles;
  integer guard;

  // The bench reads and drives everything on the falling edge, away from the
  // rising edge the DUT uses. On the active edge, reading chunk_packet gives
  // the value from before row_q loads, and releasing take there can make it
  // be seen twice: one pulse would advance two packets.
  task wait_chunk;
    begin
      guard = 0;
      while (!chunk_valid && guard < 2000) begin
        @(negedge clk);
        guard = guard + 1;
      end
    end
  endtask

  // Wait for a packet, copy it, and acknowledge with a one-cycle pulse, which
  // is what the real packer does.
  task grab_chunk;
    begin
      wait_chunk();
      got_packet = chunk_packet;
      got_len    = chunk_len;
      take = 1'b1;
      @(posedge clk);   // the DUT samples the acknowledgement exactly here
      @(negedge clk);
      take = 1'b0;
    end
  endtask

  // The "old" values: the ones the snapshot must carry.
  task load_old_values;
    begin
      s_1      = 32'h11111111;
      s_2      = 32'h22222222;
      i_sc     = 16'h0AAA;
      alpha_1  = 32'h33333333;
      lambda_1 = 32'h44444444;
      i_bat    = 16'h0BBB;
      alpha_2  = 32'h55555555;
      lambda_2 = 32'h66666666;
      v_bus    = 16'h0CCC;
      v_sc     = 16'h0DDD;
      v_bat    = 16'h0EEE;
      d_1      = 16'h0123;
      d_2      = 16'h0456;
    end
  endtask

  // All different, so any leak of a new value into the old row shows up.
  task load_new_values;
    begin
      s_1      = 32'h99999999;
      s_2      = 32'h88888888;
      i_sc     = 16'h0777;
      alpha_1  = 32'h77777777;
      lambda_1 = 32'h66666666;
      i_bat    = 16'h0555;
      alpha_2  = 32'h44444444;
      lambda_2 = 32'h33333333;
      v_bus    = 16'h0222;
      v_sc     = 16'h0111;
      v_bat    = 16'h0999;
      d_1      = 16'h0888;
      d_2      = 16'h0666;
    end
  endtask

  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Phase 1.11: Telemetry sequencer");
    $display("========================================");

    reset_n = 1'b0;
    enable  = 1'b0;
    take    = 1'b0;
    sel     = 13'h1FFF;
    load_old_values();
    repeat (5) @(posedge clk);
    reset_n = 1'b1;
    repeat (2) @(posedge clk);

    check("stopped, it offers nothing",        chunk_valid == 1'b0);
    check("stopped, it counts no drops",    drops == 16'd0);
    check("all thirteen signals give div 194", div == 8'd194);

    //------------------------------------------------------------------
    // Test 1: the row is a snapshot
    //------------------------------------------------------------------
    $display("  Freezing the row...");
    enable = 1'b1;

    // First packet of the first row.
    grab_chunk();
    check("packet 0: key 0, five words", got_packet[95:80] == 16'hFF0A);
    check("packet 0: twelve bytes",               got_len == 8'd12);
    check("packet 0: s_1, s_2, i_sc in canonical order",
          got_packet[79:0] == {32'h11111111, 32'h22222222, 16'h0AAA});

    // This is the point: the inputs change with the row half sent.
    load_new_values();

    grab_chunk();
    check("packet 1: key 1, five words", got_packet[95:80] == 16'hFF1A);
    check("packet 1: alpha_1, lambda_1, i_bat from the old snapshot",
          got_packet[79:0] == {32'h33333333, 32'h44444444, 16'h0BBB});

    grab_chunk();
    check("packet 2: key 2, five words", got_packet[95:80] == 16'hFF2A);
    check("packet 2: alpha_2, lambda_2, v_bus from the old snapshot",
          got_packet[79:0] == {32'h55555555, 32'h66666666, 16'h0CCC});

    grab_chunk();
    check("packet 3: key 3, four words", got_packet[95:80] == 16'hFF38);
    check("packet 3: ten bytes",                got_len == 8'd10);
    check("packet 3: v_sc, v_bat, d_1, d_2 from the old snapshot",
          got_packet[79:16] == {16'h0DDD, 16'h0EEE, 16'h0123, 16'h0456});

    check("once the row is done it offers no more", chunk_valid == 1'b0);

    //------------------------------------------------------------------
    // Test 2: the next row does carry the new values
    //------------------------------------------------------------------
    // The old snapshot must not stick: what freezes on the next tick is
    // whatever is there at that moment.
    grab_chunk();
    check("the next row carries the new values",
          got_packet[79:0] == {32'h99999999, 32'h88888888, 16'h0777});
    // The rest of this row is discarded to free the sequencer.
    grab_chunk(); grab_chunk(); grab_chunk();

    //------------------------------------------------------------------
    // Test 3: the period is the divider
    //------------------------------------------------------------------
    $display("  Sampling period...");
    // Measured from row start to row start, acknowledging immediately so the
    // transmitter is never the limit.
    wait_chunk();
    t_first = $time / CLK_PERIOD;
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    wait_chunk();
    t_second = $time / CLK_PERIOD;
    cycles = t_second - t_first;
    check("two rows exactly one divider apart", cycles == 194);
    $display("  (measured: %0d loop cycles, divider %0d)", cycles, div);
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    check("with no lateness no row is dropped", drops == 16'd0);

    //------------------------------------------------------------------
    // Test 4: filas perdidas
    //------------------------------------------------------------------
    // The consumer stops acknowledging. Every tick that finds the previous
    // row unfinished must be counted.
    $display("  Rows dropped through lateness...");
    repeat (194*4) @(posedge clk);
    check("a stalled consumer makes the counter rise", drops >= 16'd3);
    $display("  (counter: %0d)", drops);

    // And the link recovers: once the half-finished row is acknowledged, the
    // siguiente arranca normalmente.
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();
    wait_chunk();
    check("after the stall a new row starts again", chunk_valid == 1'b1);
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    //------------------------------------------------------------------
    // Test 5: the counter survives the stop and clears on start
    //------------------------------------------------------------------
    // The host reads the counter AFTER writing STREAM=0, so clearing it on
    // stop made it read zero every time, which is exactly the case the
    // counter exists to catch. It clears when the next run starts, which is
    // what stops two different experiments being added together.
    enable = 1'b0;
    repeat (4) @(posedge clk);
    check("stopping keeps the counter so the host can read it",
          drops >= 16'd3);
    check("stopped, it offers nothing", chunk_valid == 1'b0);

    // And the next run starts from zero.
    enable = 1'b1;
    repeat (4) @(posedge clk);
    check("restarting clears the counter", drops == 16'd0);
    enable = 1'b0;
    repeat (4) @(posedge clk);

    //------------------------------------------------------------------
    // Test 6: a single signal
    //------------------------------------------------------------------
    // The other extreme: a four-byte packet and the divider at its floor.
    $display("  Minimal selection...");
    sel = (13'd1 << SIG_V_BUS);
    load_old_values();
    repeat (2) @(posedge clk);
    check("one ADC signal gives div 20", div == 8'd20);
    enable = 1'b1;

    grab_chunk();
    check("one signal: key 0, one word", got_packet[95:80] == 16'hFF02);
    check("one signal: four bytes",          got_len == 8'd4);
    check("one signal: the value is v_bus",     got_packet[79:64] == 16'h0CCC);

    wait_chunk();
    check("one signal: the next row still arrives", chunk_valid == 1'b1);

    //------------------------------------------------------------------
    // Test 7: seleccion vacia
    //------------------------------------------------------------------
    // With no signals there are no rows. The tick keeps running but builds
    // nothing, and above all counts no drops: nothing was lost.
    take = 1'b0;
    enable = 1'b0;
    sel = 13'b0;
    repeat (4) @(posedge clk);
    enable = 1'b1;
    repeat (100) @(posedge clk);
    check("empty selection: it never offers a packet", chunk_valid == 1'b0);
    check("empty selection: it counts no drops",      drops == 16'd0);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" SEQUENCER: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
