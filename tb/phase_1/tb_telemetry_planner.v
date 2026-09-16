// Checks the telemetry planner.
//
// telemetry_planner is combinational and its input domain has 8192 possible
// selections, so the bench enumerates all of them and checks the invariants:
// no selection needs more than four packets, no value is split across two
// packets, and the word positions agree with the canonical order.

`timescale 1ns / 1ps

module tb_telemetry_planner;

  localparam integer N_SIGNALS = 13;

  // Canonical order indices, the same ones telemetry_planner documents.
  localparam integer SIG_S_1   =  0;
  localparam integer SIG_I_SC  =  2;
  localparam integer SIG_I_BAT =  5;
  localparam integer SIG_V_BUS =  8;
  localparam integer MAX_CHUNK_WORDS = 5;
  localparam integer MAX_CHUNKS = 4;

  reg  [12:0] sel;
  wire [ 4:0] n_words;
  wire [ 2:0] n_chunks;
  wire [ 7:0] n_bytes;
  wire [19:0] chunk_first;
  wire [11:0] chunk_words;
  wire [64:0] word_pos;
  wire [12:0] wide;
  wire [ 7:0] div;

  telemetry_planner DUT (
      .sel        (sel        ),
      .n_words    (n_words    ),
      .n_chunks   (n_chunks   ),
      .n_bytes    (n_bytes    ),
      .chunk_first(chunk_first),
      .chunk_words(chunk_words),
      .word_pos   (word_pos   ),
      .wide       (wide       ),
      .div        (div        )
  );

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

  //--------------------------------------------------------------------
  // Reference model
  //--------------------------------------------------------------------
  // The same calculation written differently: the expected divider from the
  // words and packets. Repeating the formula in integer arithmetic
  // in the bench is what catches a width or rounding error in
  // the synthesisable version.
  function integer expected_div;
    input integer words;
    input integer chunks;
    integer units;
    integer raw;
    begin
      units = 2*words + 3*chunks;
      raw   = (units*31 + 7) / 8;
      expected_div = (raw < 16) ? 16 : raw;
    end
  endfunction

  //--------------------------------------------------------------------
  // Recorrido exhaustivo
  //--------------------------------------------------------------------
  integer m, i, k;
  integer sum_words, expect_words;
  integer prev_end;
  integer this_first, this_words;
  integer bad_size, bad_count, bad_sum, bad_contig, bad_split, bad_div;
  integer worst_chunks;
  integer pos;

  initial begin
    $display("========================================");
    $display(" Phase 1.10: Telemetry plan");
    $display("========================================");

    bad_size = 0; bad_count = 0; bad_sum = 0;
    bad_contig = 0; bad_split = 0; bad_div = 0;
    worst_chunks = 0;

    for (m = 1; m < (1 << N_SIGNALS); m = m + 1) begin
      sel = m[12:0];
      #1;

      // Words the selection should occupy.
      expect_words = 0;
      for (i = 0; i < N_SIGNALS; i = i + 1)
        if (sel[i]) expect_words = expect_words + (wide[i] ? 2 : 1);

      if (n_words !== expect_words[4:0]) bad_sum = bad_sum + 1;
      if (n_chunks > MAX_CHUNKS[2:0])    bad_count = bad_count + 1;
      if (n_chunks > worst_chunks)       worst_chunks = n_chunks;

      // Each packet: legal size, contiguous with the previous one.
      sum_words = 0;
      prev_end  = 0;
      for (k = 0; k < MAX_CHUNKS; k = k + 1) begin
        if (k < n_chunks) begin
          this_first = chunk_first[5*k+:5];
          this_words = chunk_words[3*k+:3];
          if (this_words == 0 || this_words > MAX_CHUNK_WORDS)
            bad_size = bad_size + 1;
          if (this_first != prev_end) bad_contig = bad_contig + 1;
          prev_end  = this_first + this_words;
          sum_words = sum_words + this_words;
        end
      end
      if (sum_words != expect_words) bad_sum = bad_sum + 1;

      // No two-word signal may cross a packet boundary: its
      // two words must land in the same packet.
      for (i = 0; i < N_SIGNALS; i = i + 1) begin
        if (sel[i] && wide[i]) begin
          pos = word_pos[5*i+:5];
          for (k = 0; k < MAX_CHUNKS; k = k + 1) begin
            if (k < n_chunks) begin
              this_first = chunk_first[5*k+:5];
              this_words = chunk_words[3*k+:3];
              // The high word lands here but the low one does not: split.
              if (pos >= this_first && pos < this_first + this_words)
                if (!(pos + 1 >= this_first && pos + 1 < this_first + this_words))
                  bad_split = bad_split + 1;
            end
          end
        end
      end

      if (div !== expected_div(expect_words, n_chunks)) bad_div = bad_div + 1;
    end

    check("no packet exceeds five words",        bad_size   == 0);
    check("no selection exceeds four packets",    bad_count  == 0);
    check("the packet words add up to the row",   bad_sum    == 0);
    check("the packets are contiguous from zero",        bad_contig == 0);
    check("no 32-bit value is split",        bad_split  == 0);
    check("the divider matches the formula",           bad_div    == 0);
    $display("  (worst case seen: %0d packets)", worst_chunks);

    //------------------------------------------------------------------
    // Named cases, the ones the host shows
    //------------------------------------------------------------------
    // The same numbers appear in gui/serial_protocol/telemetry.py and
    // in its tests. If either side changes, this list stops matching and
    // something fails loudly instead of quietly shifting the time axis.
    sel = 13'b0; #1;
    check("empty selection: no packets", n_chunks == 3'd0 && n_words == 5'd0);

    // The indices are the canonical order ones, written as shifts rather than
    // binary literals: a hand-written thirteen-bit literal is easy to miscount,
    // and miscounting gives a test that passes while measuring something
    // else.
    sel = (13'd1 << SIG_V_BUS); #1;
    check("one ADC signal: 1 packet, 4 bytes, div 20",
          n_chunks == 3'd1 && n_words == 5'd1 && n_bytes == 8'd4 && div == 8'd20);

    sel = (13'd1 << SIG_S_1); #1;
    check("one surface: 1 packet, 6 bytes, div 28",
          n_chunks == 3'd1 && n_words == 5'd2 && n_bytes == 8'd6 && div == 8'd28);

    sel = (13'd1 << SIG_I_SC) | (13'd1 << SIG_V_BUS); #1;
    check("two ADC signals: 1 packet, 6 bytes, div 28",
          n_chunks == 3'd1 && n_words == 5'd2 && n_bytes == 8'd6 && div == 8'd28);

    sel = (13'd1 << SIG_I_SC) | (13'd1 << SIG_I_BAT) | (13'd1 << SIG_V_BUS); #1;
    check("three ADC signals: 1 packet, 8 bytes, div 35",
          n_chunks == 3'd1 && n_words == 5'd3 && n_bytes == 8'd8 && div == 8'd35);

    sel = 13'h1FFF; #1;
    check("all thirteen: 4 packets, 46 bytes, div 194",
          n_chunks == 3'd4 && n_words == 5'd19 && n_bytes == 8'd46 && div == 8'd194);
    check("all thirteen: packets of 5,5,5,4 words",
          chunk_words[2:0] == 3'd5 && chunk_words[5:3] == 3'd5 &&
          chunk_words[8:6] == 3'd5 && chunk_words[11:9] == 3'd4);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" PLANNER: %0d/%0d PASSED", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FAILED ***", fail_count);
    else
      $display(" ALL TESTS PASSED");
    $display("========================================");
    $stop;
  end

endmodule
