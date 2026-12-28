/**
 * @file divider.v
 * @brief Combinational restoring signed fixed-point divider with saturation.
 * @ingroup utils
 *
 * Computes `quot = num / den` in `sfix(WIDTH, FRAC)` using one restoring stage
 * per quotient bit. Does NOT guard against `den = 0` (caller bounds `den`).
 *
 * @param WIDTH  Operand and quotient width (default 32).
 * @param FRAC   Fractional bits (default 20).
 * @param num    Signed numerator.
 * @param den    Signed denominator (non-zero).
 * @param quot   Saturated signed quotient.
 */

`timescale 1ns / 1ps

module divider #(
    parameter integer WIDTH = 32,
    parameter integer FRAC  = 20
) (
    input  wire signed [WIDTH-1:0] num ,
    input  wire signed [WIDTH-1:0] den ,
    output wire signed [WIDTH-1:0] quot
);

  localparam integer DW = WIDTH + FRAC;  // width of the shifted dividend

  //------------------------------------------------------------------
  // Magnitude and sign
  //------------------------------------------------------------------
  // The most negative value has no representable opposite, so magnitudes are
  // taken one bit wider and clamped afterwards. Without this, negating
  // -2^(WIDTH-1) returns itself and the quotient comes out with the wrong
  // sign.
  wire signed [WIDTH:0] num_ext = {num[WIDTH-1], num};
  wire signed [WIDTH:0] den_ext = {den[WIDTH-1], den};

  wire [WIDTH:0] num_mag = num[WIDTH-1] ? (~num_ext + 1'b1) : num_ext;
  wire [WIDTH:0] den_mag = den[WIDTH-1] ? (~den_ext + 1'b1) : den_ext;

  wire sign_neg = num[WIDTH-1] ^ den[WIDTH-1];

  //------------------------------------------------------------------
  // Restoring division
  //------------------------------------------------------------------
  wire [DW-1:0] dividend = {{FRAC{1'b0}}, num_mag[WIDTH-1:0]} << FRAC;

  // rem[i] is the remainder before bit i is processed. One extra element so
  // stage 0 needs no special case.
  wire [WIDTH:0] rem  [0:DW];
  wire [DW-1:0]  qbit                ;
  wire [WIDTH:0] shifted [0:DW-1]    ;

  assign rem[DW] = {(WIDTH+1){1'b0}};

  genvar i;
  generate
    for (i = DW - 1; i >= 0; i = i - 1) begin : g_stage
      // Bring the next dividend bit down into the remainder.
      assign shifted[i] = {rem[i+1][WIDTH-1:0], dividend[i]};
      assign qbit[i]    = (shifted[i] >= den_mag);
      assign rem[i]     = qbit[i] ? (shifted[i] - den_mag) : shifted[i];
    end
  endgenerate

  //------------------------------------------------------------------
  // Saturation and sign
  //------------------------------------------------------------------
  // The raw quotient is DW bits and the result is WIDTH: if the high part is
  // non-zero it does not fit. Saturating beats truncating, which would return
  // a small number exactly when the true one is huge.
  localparam [WIDTH-2:0] MAG_MAX = {(WIDTH-1){1'b1}};

  wire overflow  = |qbit[DW-1:WIDTH-1];
  wire [WIDTH-2:0] mag_raw = qbit[WIDTH-2:0];
  wire [WIDTH-2:0] mag_sat = overflow ? MAG_MAX : mag_raw;

  assign quot = sign_neg ? -{1'b0, mag_sat} : {1'b0, mag_sat};

endmodule
