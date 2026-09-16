// Signed fixed-point division, combinational and saturating:
// quot = num / den in sfix(WIDTH, FRAC).
//
// Needed by the decoupling, which divides the super-twisting action by the
// plant input gain. That gain depends on v_bus and the currents, so it cannot
// be folded into a constant and has to be divided out every loop cycle.
//
// Combinational for the same reason as sqrt.v: the loop runs at 250 kHz, and
// there are 4 us of budget for a path that synthesises in hundreds of
// nanoseconds. Pipelining it would put dead time back into the loop.
//
// Algorithm: restoring division, one quotient bit per stage. The dividend is
// shifted left FRAC places first, which is what leaves the result in the same
// format as the operands.
//
// Does NOT guard against a zero denominator: den = 0 saturates the quotient,
// which is bounded but meaningless. Bounding the denominator is the caller's
// job, since only there is it known what minimum is physically sensible. See
// decoupling.v.
//
//   WIDTH  Operand and result width.
//   FRAC   Fractional bits. quot keeps the same format.
//   num    Numerator, signed.
//   den    Denominator, signed.
//   quot   Saturated quotient, signed.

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
