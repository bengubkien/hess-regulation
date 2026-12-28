/**
 * @file s_sc.v
 * @brief Cross-coupled sliding surface for the supercapacitor converter.
 * @ingroup control
 *
 * Computes `s_sc = (v_bus - v_bus_ref) + k_2 * (i_sc - i_sc_ref)` with
 * `k_2 = 0.05` and saturating arithmetic.
 *
 * @param v_bus, v_bus_ref  Bus voltage and reference, `sfix32_En20`.
 * @param i_sc, i_sc_ref    Supercapacitor current and reference, `sfix32_En20`.
 * @param s_sc              Sliding surface output, `sfix32_En20`.
 */

`timescale 1 ns / 1 ns

module s_sc
          (v_bus,
           v_bus_ref,
           i_sc_ref,
           i_sc,
           s_sc);


  input   signed [31:0] v_bus;  // sfix32_En20
  input   signed [31:0] v_bus_ref;  // sfix32_En20
  input   signed [31:0] i_sc_ref;  // sfix32_En20
  input   signed [31:0] i_sc;  // sfix32_En20
  output  signed [31:0] s_sc;  // sfix32_En20


  wire signed [32:0] e_v_bus_sub_cast;  // sfix33_En20
  wire signed [32:0] e_v_bus_sub_cast_1;  // sfix33_En20
  wire signed [32:0] e_v_bus_sub_temp;  // sfix33_En20
  wire signed [31:0] e_v_bus_out1;  // sfix32_En20
  wire signed [32:0] e_i_sc_sub_cast;  // sfix33_En20
  wire signed [32:0] e_i_sc_sub_cast_1;  // sfix33_En20
  wire signed [32:0] e_i_sc_out1;  // sfix33_En20
  wire signed [65:0] k_2_mul_temp;  // sfix66_En56
  wire signed [31:0] k_2_out1;  // sfix32_En20
  wire signed [32:0] s_sc_add_add_cast;  // sfix33_En20
  wire signed [32:0] s_sc_add_add_cast_1;  // sfix33_En20
  wire signed [32:0] s_sc_add_add_temp;  // sfix33_En20
  wire signed [31:0] s_sc_add_out1;  // sfix32_En20


  assign e_v_bus_sub_cast = {v_bus[31], v_bus};
  assign e_v_bus_sub_cast_1 = {v_bus_ref[31], v_bus_ref};
  assign e_v_bus_sub_temp = e_v_bus_sub_cast - e_v_bus_sub_cast_1;
  assign e_v_bus_out1 = ((e_v_bus_sub_temp[32] == 1'b0) && (e_v_bus_sub_temp[31] != 1'b0) ? 32'sb01111111111111111111111111111111 :
              ((e_v_bus_sub_temp[32] == 1'b1) && (e_v_bus_sub_temp[31] != 1'b1) ? 32'sb10000000000000000000000000000000 :
              $signed(e_v_bus_sub_temp[31:0])));

  assign e_i_sc_sub_cast = {i_sc[31], i_sc};
  assign e_i_sc_sub_cast_1 = {i_sc_ref[31], i_sc_ref};
  assign e_i_sc_out1 = e_i_sc_sub_cast - e_i_sc_sub_cast_1;

  assign k_2_mul_temp = 33'sh0CCCCCCCD * e_i_sc_out1;
  assign k_2_out1 = {{2{k_2_mul_temp[65]}}, k_2_mul_temp[65:36]};

  assign s_sc_add_add_cast = {e_v_bus_out1[31], e_v_bus_out1};
  assign s_sc_add_add_cast_1 = {k_2_out1[31], k_2_out1};
  assign s_sc_add_add_temp = s_sc_add_add_cast + s_sc_add_add_cast_1;
  assign s_sc_add_out1 = ((s_sc_add_add_temp[32] == 1'b0) && (s_sc_add_add_temp[31] != 1'b0) ? 32'sb01111111111111111111111111111111 :
              ((s_sc_add_add_temp[32] == 1'b1) && (s_sc_add_add_temp[31] != 1'b1) ? 32'sb10000000000000000000000000000000 :
              $signed(s_sc_add_add_temp[31:0])));

  assign s_sc = s_sc_add_out1;

endmodule
