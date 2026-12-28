/**
 * @file s_current.v
 * @brief Pure-current sliding surface `s = i - i_ref` (saturating).
 * @ingroup control
 *
 * Startup/commissioning surface without cross-coupling (`k_2 = 1`, unlike
 * `s_sc` where current enters scaled by `k_2 = 0.05`).
 *
 * @param i      Measured current, `sfix32_En20`.
 * @param i_ref  Current reference, `sfix32_En20`.
 * @param s      Sliding surface output, `sfix32_En20`.
 */

`timescale 1 ns / 1 ns

module s_current
          (i,
           i_ref,
           s);


  input   signed [31:0] i;      // sfix32_En20
  input   signed [31:0] i_ref;  // sfix32_En20
  output  signed [31:0] s;      // sfix32_En20


  wire signed [32:0] sub_cast  ;  // sfix33_En20
  wire signed [32:0] sub_cast_1;  // sfix33_En20
  wire signed [32:0] sub_temp  ;  // sfix33_En20


  assign sub_cast   = {i[31], i};
  assign sub_cast_1 = {i_ref[31], i_ref};
  assign sub_temp   = sub_cast - sub_cast_1;

  assign s = ((sub_temp[32] == 1'b0) && (sub_temp[31] != 1'b0) ? 32'sb01111111111111111111111111111111 :
              ((sub_temp[32] == 1'b1) && (sub_temp[31] != 1'b1) ? 32'sb10000000000000000000000000000000 :
              $signed(sub_temp[31:0])));

endmodule
