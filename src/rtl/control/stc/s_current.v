//======================================================================
//
// @file       s_current.v
// @brief      Superficie de deslizamiento de corriente pura, sin acoplamiento
//             cruzado.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    s_current
// @brief     Calcula s = i - i_ref para el control STC.
//
// @details
// Es la superficie con la que se pone en marcha cada convertidor por
// separado: el lazo sigue una referencia de corriente y nada más. Las
// superficies cruzadas de s_bat y s_sc agregan a esto un término de la otra
// variable de estado, y son el paso siguiente, no el primero.
//
// Por qué existe como módulo aparte en vez de anular un término de los otros
// dos:
//
//   - En s_bat alcanzaría con poner k_1 = 0, porque el error de corriente ya
//     entra con ganancia unitaria.
//   - En s_sc no. Ahí la corriente es el término secundario y entra
//     multiplicada por k_2 = 0.05, así que anular el término de tensión
//     dejaría una superficie veinte veces más chica y con ella el lazo
//     cerraría con una ganancia efectiva veinte veces menor. La versión de
//     corriente pura necesita k_2 = 1, que ya no es la misma expresión.
//
// Dejar s_bat y s_sc intactos también deja intactos sus bancos de prueba, que
// verifican las superficies del trabajo publicado.
//
// Aritmética sfix32_En20 con saturación, igual que el término equivalente de
// s_bat: una diferencia de dos números de 32 bits no entra en 32 bits, y
// saturar es preferible a envolver, que le cambiaría el signo a la superficie
// justo cuando el error es más grande.
//
// @port      i      - Entrada, 32-bit (sfix32_En20), Corriente medida.
// @port      i_ref  - Entrada, 32-bit (sfix32_En20), Referencia de corriente.
// @port      s      - Salida , 32-bit (sfix32_En20), Superficie calculada.
//======================================================================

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
