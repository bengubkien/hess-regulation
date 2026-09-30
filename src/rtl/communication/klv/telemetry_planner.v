// Turns a signal selection into a packing plan: how many packets, which words
// each one carries, and how many loop cycles apart samples can be taken.
//
// Telemetry no longer has one packet per combination of signals. The host
// sends a thirteen-bit mask (register 0x02) and the board builds the packets
// itself. This module decides how. It touches no data, only the mask.
//
// It is instantiated twice on purpose:
//
//   - in telemetry_sequencer, loop domain, to build the packets;
//   - in uart_rx_decoder, clk_50 domain, to answer register 0x03 (the divider)
//     without crossing domains.
//
// Two instances of a combinational module cannot disagree. A hand-duplicated
// function could, and the disagreement would be the host rebuilding its time
// axis with a period the board is not using: silent, and fatal to the
// measurement.
//
// Canonical order
// ---------------
// The order signals travel in on the wire. Not the order the host displays
// them in, nor the CSV column order: it is chosen so the greedy packing does
// not waste room.
//
//   index  signal     words  source
//   -----  --------   -----  -----------------------------------------
//     0    s_1          2    converter 1 (battery) surface, En20
//     1    s_2          2    converter 2 (SC) surface, En20
//     2    i_sc         1    raw ADC count, channel 1
//     3    alpha_1      2    STC 1 gain in use, En12
//     4    lambda_1     2    STC 1 gain in use, En12
//     5    i_bat        1    raw ADC count, channel 3
//     6    alpha_2      2    STC 2 gain in use, En12
//     7    lambda_2     2    STC 2 gain in use, En12
//     8    v_bus        1    raw ADC count, channel 2
//     9    v_sc         1    raw ADC count, channel 4
//    10    v_bat        1    raw ADC count, channel 5
//    11    d_1          1    duty cycle 1, ufix12
//    12    d_2          1    duty cycle 2, ufix12
//
// Two-word (32-bit) and one-word (16-bit) signals alternate. With the five ADC
// channels grouped at the front, the greedy packing left one-word holes in
// three consecutive packets and the full selection needed five; interleaved
// they fit in four, the arithmetic minimum (19 words / 5 per packet). Checked
// by enumerating all 8191 selections: none exceeds four packets. See
// tb_telemetry_planner.
//
// A value is never split across two packets, which is what lets the host drop
// an incomplete row without keeping half a number.
//
// Sample divider
// --------------
// The board sets the sampling instant, not the PC. The divider comes from here
// and is published in register 0x03; the host rebuilds t[n] = n * div / 250k.
//
// The budget is the wire: 921600 baud, 8N1, ten bits per byte, about 92600
// bytes/s. A byte takes ~10.9 us, and roughly one loop cycle is lost between
// packets while the packer notices the transmitter is free. So a row costs
//
//     units = 2*words + 2*packets + 1*packets
//             \______/  \________/  \________/
//               data     headers      gaps
//
// and the divider is 31/8 = 3.875 loop cycles per unit, the 250 kHz period
// divided by 65 % of the wire bandwidth. That 35 % margin is what keeps the
// sequencer's dropped-row count at zero: without it, one row's packet would
// still be going out when the next row's tick arrives, and the host's time
// axis, which assumes consecutive rows, would drift unnoticed.
//
// The floor of 16 is prudence rather than the wire: a single-signal selection
// would give 20, and there is no reason to sample faster than that.
//
//   sel          Selected signal mask.
//   n_words      16-bit words in a row, 0-19.
//   n_chunks     Packets a row occupies, 0-4.
//   n_bytes      Bytes on the wire per row, headers included.
//   chunk_first  Four 5-bit fields: first word of each packet.
//   chunk_words  Four 3-bit fields: words in each packet.
//   word_pos     Thirteen 5-bit fields: where each signal falls in the row.
//   wide         Which signals take two words. Constant.
//   div          Loop clock divider for the sampling period.

`timescale 1ns / 1ps

module telemetry_planner (
    input      [12:0] sel        ,
    output reg [ 4:0] n_words    ,
    output reg [ 2:0] n_chunks   ,
    output reg [ 7:0] n_bytes    ,
    output reg [19:0] chunk_first,
    output reg [11:0] chunk_words,
    output reg [64:0] word_pos   ,
    output     [12:0] wide       ,
    output reg [ 7:0] div
);

  //------------------------------------------------------------------
  // Format parameters
  //------------------------------------------------------------------
  // The KLV length field is 4 bits and the internal packet path is 96 bits:
  // twelve bytes, two of header and ten of data. Ten bytes is five 16-bit
  // words.
  localparam integer MAX_CHUNK_WORDS = 5 ;
  localparam integer N_SIGNALS       = 13;

  // Minimum divider. See the header.
  localparam [7:0] DIV_FLOOR = 8'd16;

  //------------------------------------------------------------------
  // Width of each signal, in 16-bit words
  //------------------------------------------------------------------
  // The 32-bit ones (surfaces and gains) take two words; ADC counts and duty
  // cycles take one. They go at their native width: promoting everything to
  // 32 bits would cost nearly twice the wire for not one extra bit of
  // information.
  //
  // Also published as the constant mask `wide`, so the sequencer does not have
  // to repeat the table. A second copy of each signal's width is exactly the
  // kind of duplication that goes stale on one side only.
  //
  //                index   12 11 10  9  8  7  6  5  4  3  2  1  0
  //                signal  d2 d1 vb vs vB l2 a2 ib l1 a1 is s2 s1
  assign wide = 13'b0_0_0_0_0_1_1_0_1_1_0_1_1;

  function [2:0] words_of;
    input integer index;
    begin
      case (index)
        0, 1      : words_of = 3'd2;  // s_1, s_2
        3, 4      : words_of = 3'd2;  // alpha_1, lambda_1
        6, 7      : words_of = 3'd2;  // alpha_2, lambda_2
        default   : words_of = 3'd1;  // ADC counts and duty cycles
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // Greedy packing
  //------------------------------------------------------------------
  // Walk the canonical order once. Each selected signal goes into the current
  // packet if it fits; otherwise that packet is closed and a new one opened.
  // Nothing is split and nothing is reordered, so the host can repeat the same
  // calculation from the same mask and reach the same plan.
  integer i        ;
  reg [2:0] size   ;
  reg [4:0] w      ;  // current word within the row
  reg [2:0] fill   ;  // words already in the current packet
  reg [2:0] k      ;  // current packet

  always @(*) begin
    chunk_first = 20'b0;
    chunk_words = 12'b0;
    word_pos    = 65'b0;
    // See the note on `p` in telemetry_sequencer: without a starting value
    // this infers a latch on a temporary.
    size        =  3'd0;
    w           =  5'd0;
    fill        =  3'd0;
    k           =  3'd0;

    for (i = 0; i < N_SIGNALS; i = i + 1) begin
      if (sel[i]) begin
        size = words_of(i);
        if (fill + size > MAX_CHUNK_WORDS[2:0]) begin
          chunk_words[3*k+:3] = fill;
          k                   = k + 3'd1;
          fill                = 3'd0;
        end
        if (fill == 3'd0) chunk_first[5*k+:5] = w;
        word_pos[5*i+:5] = w         ;
        fill             = fill + size;
        w                = w    + size;
      end
    end

    // The last packet is closed outside the loop. With the mask at zero there
    // is none to close, which is telemetry stopped.
    if (fill != 3'd0) begin
      chunk_words[3*k+:3] = fill;
      k                   = k + 3'd1;
    end

    n_words  = w;
    n_chunks = k;
    // Eight bits on each side: 2*19 + 2*4 = 46 fits easily, but the left
    // term used to be written with nine and Quartus truncated it.
    n_bytes  = {2'b0, w, 1'b0} + {4'b0, k, 1'b0};  // 2*words + 2*packets
  end

  //------------------------------------------------------------------
  // Divider
  //------------------------------------------------------------------
  // units = 2*words + 3*packets, and div = ceil(units * 31 / 8). 31 is 32-1,
  // so the multiply is a shift and a subtract.
  reg [15:0] units;
  reg [15:0] scaled;

  always @(*) begin
    units  = {10'b0, n_words, 1'b0} + {11'b0, n_chunks} + {10'b0, n_chunks, 1'b0};
    scaled = ((units << 5) - units + 16'd7) >> 3;
    div    = (scaled < {8'b0, DIV_FLOOR}) ? DIV_FLOOR : scaled[7:0];
  end

endmodule
