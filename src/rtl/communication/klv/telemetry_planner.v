/**
 * @file telemetry_planner.v
 * @brief Combinational KLV packet layout and sample-divider planner.
 * @ingroup communication
 *
 * Maps the 13-bit selection mask (register `0x02`) to packet boundaries (max 4
 * chunks of up to 5 words, never splitting a 32-bit signal) and the board's
 * sampling divider (`div = max(16, (31 * units) >> 3)`, 35% UART headroom at
 * 921600 baud). Instantiated identically in `telemetry_sequencer` (`loop_clk`)
 * and `uart_rx_decoder` (`clk_50`, register `0x03`) so both always agree.
 *
 * Canonical interleaved signal order (`sel[0..12]`):
 * @verbatim
 *   0:s_1(2w) 1:s_2(2w) 2:i_sc(1w) 3:alpha_1(2w) 4:lambda_1(2w) 5:i_bat(1w)
 *   6:alpha_2(2w) 7:lambda_2(2w) 8:v_bus(1w) 9:v_sc(1w) 10:v_bat(1w)
 *   11:d_1(1w) 12:d_2(1w)
 * @endverbatim
 *
 * @param sel          13-bit telemetry signal selection mask.
 * @param n_words      Total 16-bit words per row (0..19).
 * @param n_chunks     KLV packets per row (0..4).
 * @param n_bytes      Total wire bytes per row including headers.
 * @param chunk_first  Four 5-bit starting word indices per chunk.
 * @param chunk_words  Four 3-bit word counts per chunk.
 * @param word_pos     Thirteen 5-bit starting word offsets per signal.
 * @param wide         Constant mask marking 2-word (32-bit) signals.
 * @param div          250 kHz loop-clock divider for register `0x03`.
 */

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
