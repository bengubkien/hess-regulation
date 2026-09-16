// Pure current sliding surface, s = i - i_ref, with no cross coupling.
//
// This is what each converter starts on: the loop follows a current reference
// and nothing else. s_bat and s_sc add a term from the other state variable.
//
// It exists as its own module rather than as a zeroed term in the other two
// because zeroing does not work for s_sc: there the current is the secondary
// term and enters multiplied by k_2 = 0.05, so dropping the voltage term would
// leave a surface twenty times smaller and an effective loop gain to match.
// The pure current version needs k_2 = 1, which is a different expression.
//
// Combinational, sfix32_En20 with saturating subtract.
//
//   i, i_ref  Measured current and its reference.
//   s         The surface.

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
