//======================================================================
//
// @file       s_bat.v
// @brief      Calculador de la superficie de deslizamiento para el
//             convertidor de la batería.
//
// @author     bengubkien
// @date       2026-03-26
//
//======================================================================

//======================================================================
// @module    s_bat
// @brief     Calcula la superficie de deslizamiento s_bat para el control STC.
//
// @details
// Implementa la ecuación: s_bat = (i_bat - i_bat_ref) + k_1 * (v_sc - v_sc_ref)
// donde k_1 es una ganancia sintonizada para la estabilidad y performance del sistema.
// El módulo es puramente combinacional y utiliza aritmética de punto fijo
// sfix32_En20 con saturación en las operaciones.
//
// @port      i_bat     - Entrada, 32-bit (sfix32_En20), Corriente medida de la batería.
// @port      i_bat_ref - Entrada, 32-bit (sfix32_En20), Referencia de corriente de la batería.
// @port      v_sc_ref  - Entrada, 32-bit (sfix32_En20), Referencia de tensión del supercapacitor.
// @port      v_sc      - Entrada, 32-bit (sfix32_En20), Tensión medida del supercapacitor.
// @port      s_bat     - Salida , 32-bit (sfix32_En20), Valor calculado de la superficie s_bat.
//======================================================================

`timescale 1 ns / 1 ns

module s_bat
          (i_bat,
           i_bat_ref,
           v_sc_ref,
           v_sc,
           s_bat);


  input   signed [31:0] i_bat;  // sfix32_En20
  input   signed [31:0] i_bat_ref;  // sfix32_En20
  input   signed [31:0] v_sc_ref;  // sfix32_En20
  input   signed [31:0] v_sc;  // sfix32_En20
  output  signed [31:0] s_bat;  // sfix32_En20


  wire signed [32:0] e_i_bat_sub_cast;  // sfix33_En20
  wire signed [32:0] e_i_bat_sub_cast_1;  // sfix33_En20
  wire signed [32:0] e_i_bat_sub_temp;  // sfix33_En20
  wire signed [31:0] e_i_bat_out1;  // sfix32_En20
  wire signed [32:0] e_v_SC_sub_cast;  // sfix33_En20
  wire signed [32:0] e_v_SC_sub_cast_1;  // sfix33_En20
  wire signed [32:0] e_v_SC_out1;  // sfix33_En20
  wire signed [65:0] k_1_mul_temp;  // sfix66_En47
  wire signed [31:0] k_1_out1;  // sfix32_En20
  wire signed [32:0] s_bat_add_add_cast;  // sfix33_En20
  wire signed [32:0] s_bat_add_add_cast_1;  // sfix33_En20
  wire signed [32:0] s_bat_add_add_temp;  // sfix33_En20
  wire signed [31:0] s_bat_add_out1;  // sfix32_En20


  assign e_i_bat_sub_cast = {i_bat[31], i_bat};
  assign e_i_bat_sub_cast_1 = {i_bat_ref[31], i_bat_ref};
  assign e_i_bat_sub_temp = e_i_bat_sub_cast - e_i_bat_sub_cast_1;
  assign e_i_bat_out1 = ((e_i_bat_sub_temp[32] == 1'b0) && (e_i_bat_sub_temp[31] != 1'b0) ? 32'sb01111111111111111111111111111111 :
              ((e_i_bat_sub_temp[32] == 1'b1) && (e_i_bat_sub_temp[31] != 1'b1) ? 32'sb10000000000000000000000000000000 :
              $signed(e_i_bat_sub_temp[31:0])));

  assign e_v_SC_sub_cast = {v_sc[31], v_sc};
  assign e_v_SC_sub_cast_1 = {v_sc_ref[31], v_sc_ref};
  assign e_v_SC_out1 = e_v_SC_sub_cast - e_v_SC_sub_cast_1;

  assign k_1_mul_temp = 33'sh0A0000000 * e_v_SC_out1;
  assign k_1_out1 = ((k_1_mul_temp[65] == 1'b0) && (k_1_mul_temp[64:58] != 7'b0000000) ? 32'sb01111111111111111111111111111111 :
              ((k_1_mul_temp[65] == 1'b1) && (k_1_mul_temp[64:58] != 7'b1111111) ? 32'sb10000000000000000000000000000000 :
              $signed(k_1_mul_temp[58:27])));

  assign s_bat_add_add_cast = {e_i_bat_out1[31], e_i_bat_out1};
  assign s_bat_add_add_cast_1 = {k_1_out1[31], k_1_out1};
  assign s_bat_add_add_temp = s_bat_add_add_cast + s_bat_add_add_cast_1;
  assign s_bat_add_out1 = ((s_bat_add_add_temp[32] == 1'b0) && (s_bat_add_add_temp[31] != 1'b0) ? 32'sb01111111111111111111111111111111 :
              ((s_bat_add_add_temp[32] == 1'b1) && (s_bat_add_add_temp[31] != 1'b1) ? 32'sb10000000000000000000000000000000 :
              $signed(s_bat_add_add_temp[31:0])));

  assign s_bat = s_bat_add_out1;

endmodule
