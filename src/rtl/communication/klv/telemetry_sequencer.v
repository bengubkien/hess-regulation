/**
 * @file telemetry_sequencer.v
 * @brief Snapshots selected telemetry signals on one loop edge and emits chunks.
 * @ingroup communication
 *
 * Paces rows on `loop_clk / div` (from `telemetry_planner`) so the host
 * reconstructs `t[n] = n * div / 250e3` without wire timestamps. Freezes the
 * packed row in one clock edge (`row_q <= row_c`) and hands out up to 4 KLV
 * chunks (`take` advances). Late ticks while a row is still sending are
 * discarded and counted in `drops` (register `0x04`). Note: raw `adc_channel_*`
 * inputs come from `sampling_clk` (25 MHz) unsynchronised.
 *
 * @param clk           Control loop clock (250 kHz).
 * @param reset_n       Synchronous, active low.
 * @param enable        Telemetry run flag (register `0x01`).
 * @param sel           13-bit signal mask (`loop_clk` domain).
 * @param take          1-cycle pulse from `klv_packer` consuming a chunk.
 * @param s_1..d_2      Thirteen telemetry inputs in canonical order.
 * @param chunk_packet  Assembled KLV chunk including 2-byte header.
 * @param chunk_len     Chunk length in bytes.
 * @param chunk_valid   High while a chunk is waiting for `klv_packer`.
 * @param div           Active sample divider from `telemetry_planner`.
 * @param drops         Saturating dropped-row counter (register `0x04`).
 */

`timescale 1ns / 1ps

module telemetry_sequencer (
    input                clk         ,
    input                reset_n     ,
    input                enable      ,
    input      [   12:0] sel         ,
    input                take        ,

    // The thirteen signals in canonical order. See telemetry_planner.
    input signed [31:0]  s_1         ,
    input signed [31:0]  s_2         ,
    input        [15:0]  i_sc        ,
    input signed [31:0]  alpha_1     ,
    input signed [31:0]  lambda_1    ,
    input        [15:0]  i_bat       ,
    input signed [31:0]  alpha_2     ,
    input signed [31:0]  lambda_2    ,
    input        [15:0]  v_bus       ,
    input        [15:0]  v_sc        ,
    input        [15:0]  v_bat       ,
    input        [15:0]  d_1         ,
    input        [15:0]  d_2         ,

    output     [12*8-1:0] chunk_packet,
    output     [     7:0] chunk_len   ,
    output                chunk_valid ,
    output     [     7:0] div         ,
    output reg [    15:0] drops = 16'b0
);

  localparam integer N_SIGNALS  = 13 ;
  // Most 16-bit words a row can hold: 5 one-word signals plus 6 two-word
  // ones, the worst case with everything selected.
  localparam integer MAX_WORDS  = 19 ;
  // First telemetry KLV key. Packet k carries key FIRST_KEY + k, so the key
  // is the chunk number: it says which part of the row this is, and the host,
  // which knows the mask, knows what is inside. No identifier is needed in
  // the value.
  localparam [3:0] FIRST_KEY = 4'd0;

  //------------------------------------------------------------------
  // Packing plan
  //------------------------------------------------------------------
  wire [ 4:0] n_words    ;
  wire [ 2:0] n_chunks   ;
  wire [ 7:0] n_bytes    ;
  wire [19:0] chunk_first;
  wire [11:0] chunk_words;
  wire [64:0] word_pos   ;
  wire [12:0] wide       ;

  telemetry_planner PLANNER_INST (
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

  //------------------------------------------------------------------
  // The thirteen signals, on a bus indexed by the canonical order
  //------------------------------------------------------------------
  // The 16-bit ones sit in the low half of their slot and the high half is
  // ignored. A flat bus rather than an array so the loop's variable index is a
  // part select and does not depend on how each tool treats an array of
  // wires.
  wire [N_SIGNALS*32-1:0] vals;

  assign vals = {
      {16'b0, d_2     },  // 12
      {16'b0, d_1     },  // 11
      {16'b0, v_bat   },  // 10
      {16'b0, v_sc    },  //  9
      {16'b0, v_bus   },  //  8
      lambda_2         ,  //  7
      alpha_2          ,  //  6
      {16'b0, i_bat   },  //  5
      lambda_1         ,  //  4
      alpha_1          ,  //  3
      {16'b0, i_sc    },  //  2
      s_2              ,  //  1
      s_1                 //  0
  };

  //------------------------------------------------------------------
  // The packed row, combinational
  //------------------------------------------------------------------
  // Each selected signal is written at the position the plan gave it. The
  // 32-bit ones go high word first, the network order the rest of the protocol
  // uses.
  //
  // Unselected positions stay zero and are never transmitted: each packet's
  // length comes from the plan, not from this vector.
  reg [MAX_WORDS*16-1:0] row_c;
  reg [MAX_WORDS*16-1:0] row_q = {(MAX_WORDS*16){1'b0}};

  integer i  ;
  reg [4:0] p;

  always @(*) begin
    row_c = {(MAX_WORDS*16){1'b0}};
    // Given a starting value: without one, p keeps the previous iteration's
    // value on unselected signals and Quartus infers a latch. The result does
    // not change, since it is written before each read, but a latch in a
    // combinational block is a warning you then have to look at and dismiss.
    p = 5'd0;
    for (i = 0; i < N_SIGNALS; i = i + 1) begin
      if (sel[i]) begin
        p = word_pos[5*i+:5];
        if (wide[i]) begin
          row_c[16*p+:16]        = vals[32*i+16+:16];
          row_c[16*(p+5'd1)+:16] = vals[32*i+:16]   ;
        end else begin
          row_c[16*p+:16] = vals[32*i+:16];
        end
      end
    end
  end

  //------------------------------------------------------------------
  // Sampling tick
  //------------------------------------------------------------------
  reg [7:0] div_cnt = 8'b0;
  wire      tick           ;

  assign tick = (div_cnt >= div - 8'd1);

  //------------------------------------------------------------------
  // Handing out the row's packets
  //------------------------------------------------------------------
  reg       busy = 1'b0;
  reg [2:0] k    = 3'd0;

  // Start edge. The dropped-row counter is cleared here and not when enable
  // falls, because the host reads it just after stopping: clearing it on stop
  // would make it read zero every time, which is exactly the case the counter
  // exists to catch.
  reg  enable_q = 1'b0;
  wire enable_rise;

  assign enable_rise = enable & ~enable_q;

  // The current packet is the row's last and the packer has just taken it: the
  // sequencer is free this same cycle, so a tick landing here starts a new row
  // instead of counting as a drop.
  wire last_taken;
  wire free_now  ;

  assign last_taken = busy & take & (k == n_chunks - 3'd1);
  assign free_now   = ~busy | last_taken                  ;

  always @(posedge clk) begin
    enable_q <= enable;

    if (!reset_n) begin
      busy    <=  1'b0;
      k       <=  3'd0;
      div_cnt <=  8'b0;
      drops   <= 16'b0;
    end else if (!enable) begin
      // Stop: the half-finished row and the divider are dropped, but the
      // dropped-row counter is kept. That is what the host comes to read.
      busy    <= 1'b0;
      k       <= 3'd0;
      div_cnt <= 8'b0;
    end else begin
      // Each run starts its count from zero. busy has just gone back to zero
      // this cycle, so there is no drop to count and the clear cannot
      // overwrite an increment.
      if (enable_rise) drops <= 16'b0;
      div_cnt <= tick ? 8'b0 : div_cnt + 8'd1;

      // Packet advance. Deliberately before the tick: if both land in the
      // same cycle the tick's assignment wins, which starts the new row
      // without losing a period.
      if (busy && take) begin
        if (k == n_chunks - 3'd1) busy <= 1'b0       ;
        else                      k    <= k + 3'd1   ;
      end

      if (tick) begin
        if (!free_now) begin
          // Saturating rather than wrapping: a counter back at zero reads as
          // a clean run, which is the wrong conclusion.
          if (drops != 16'hFFFF) drops <= drops + 16'd1;
        end else if (n_chunks != 3'd0) begin
          row_q <= row_c;  // the snapshot: the whole row, one edge
          k     <= 3'd0  ;
          busy  <= 1'b1  ;
        end
      end
    end
  end

  //------------------------------------------------------------------
  // Building the current KLV packet
  //------------------------------------------------------------------
  // Five 16-bit slots taken from the frozen row, starting at the packet's
  // first word. Slots past the packet length are not transmitted, since
  // chunk_len excludes them, but are forced to zero so they are not undefined
  // in simulation.
  wire [4:0] first_word;
  wire [2:0] this_words;

  assign first_word = chunk_first[5*k+:5];
  assign this_words = chunk_words[3*k+:3];

  // The row is passed as an argument rather than read inside the function.
  // That is deliberate: a continuous assignment takes its sensitivity from the
  // signals in the expression, so a function reading row_q behind its back
  // leaves the assignment unevaluated when the snapshot changes but k does
  // not. That happens on the first row of every start, where k is already
  // zero: simulation delivered the previous packet and synthesis, which
  // flattens the function into combinational logic, did not. A mismatch
  // between the two is worse than a bug, because it passes the testbenches on
  // broken hardware.
  function [15:0] slot;
    input [MAX_WORDS*16-1:0] row;
    input [4:0]              index;
    begin
      slot = (index < MAX_WORDS[4:0]) ? row[16*index+:16] : 16'b0;
    end
  endfunction

  assign chunk_packet = {
      8'hFF                                ,
      FIRST_KEY + {1'b0, k}, {this_words, 1'b0},  // key and value length
      slot(row_q, first_word        )       ,
      slot(row_q, first_word + 5'd1 )       ,
      slot(row_q, first_word + 5'd2 )       ,
      slot(row_q, first_word + 5'd3 )       ,
      slot(row_q, first_word + 5'd4 )
  };

  // Two header bytes plus two bytes per word.
  assign chunk_len   = {4'b0, this_words, 1'b0} + 8'd2;
  assign chunk_valid = busy                            ;

endmodule
