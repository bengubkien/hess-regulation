//======================================================================
//
// @file       sqrt.v
// @brief      Módulo de raíz cuadrada segmentada (pipelined sqrt).
//
// @author     bengubkien
// @date       2026-03-26
//
//======================================================================

//======================================================================
// @module    Sqrt
// @brief     Calcula la raíz cuadrada de un número de 32 bits en punto fijo.
//
// @details
// Implementa un algoritmo de raíz cuadrada sin resta (non-restoring), ahora
// puramente combinacional.
//
// Venía segmentado en 28 etapas, y avanzaba una etapa por ciclo del lazo de
// control. Como ese lazo corre a 250 kHz, la latencia efectiva no eran 28
// ciclos de reloj rápido sino 28 ciclos de 4 us: 112 us de retardo muerto
// dentro del lazo. Medido en tb_stc_current, eso deja al Super-Twisting sin
// ninguna ganancia utilizable, porque en 112 us la corriente del inductor ya
// se movió más de 13 A y el control todavía no vio su propia acción.
//
// Quitar los registros es legítimo porque el algoritmo es de avance puro: cada
// etapa lee sólo la anterior, así que sin registros queda un grafo
// combinacional sin realimentación. Y el presupuesto de tiempo es enorme: hay
// 4 us de período para un camino que sintetiza en el orden de cientos de
// nanosegundos. La alternativa era llevar el pipeline al reloj de 82 MHz, que
// obliga a cruzar dominios con un bus de 32 bits y a agregar un reloj a este
// módulo y a los dos que lo contienen.
//
// Efecto secundario: stc.v ya no necesita sus tres cadenas de 28 registros de
// 32 bits para alinear lambda y el signo con esta salida, lo que ahorra unos
// 2700 flip-flops por instancia del controlador.
//
// @note Este archivo salió de HDL Coder y esta transformación se hizo encima.
//       Regenerarlo desde Simulink la deshace.
//
// @port      din    - Entrada, 32-bit (sfix32_En20), Dato de entrada.
// @port      dout   - Salida , 32-bit (sfix32_En20), Raíz cuadrada calculada.
//======================================================================

`timescale 1 ns / 1 ns

module Sqrt
          (din,
           dout);


  input   signed [31:0] din;  // sfix32_En20
  output  signed [31:0] dout;  // sfix32_En20


  wire [7:0] Root_Square3_temp1;  // ufix8
  wire [63:0] resizedin;  // ufix64_En40
  wire [63:0] resizedin_temp;  // ufix64
  wire [7:0] din_temp_0;  // ufix8
  wire cmp0;  // ufix1
  wire [3:0] root_0_temp0;  // ufix4
  wire [3:0] root_0_temp1;  // ufix4
  wire [3:0] Root_0;  // ufix4
  wire [3:0] currentRoot1_p;  // ufix4
  wire [7:0] Root_Square3_temp0;  // ufix8
  wire [7:0] Root_Square0;  // ufix8
  wire [7:0] currentRoot_Square1_p;  // ufix8
  wire [1:0] constant_01;  // ufix2
  wire [9:0] prevRoot_Square_extend1;  // ufix10
  wire [1:0] constant_01_1;  // ufix2
  wire [5:0] prevRoot_extend1;  // ufix6
  wire [10:0] adder_add_temp;  // ufix11
  wire [10:0] adder_1;  // ufix11
  wire [10:0] adder_2;  // ufix11
  wire [9:0] Root_Square4_temp1;  // ufix10
  wire [63:0] resizedin1_p;  // ufix64
  wire [9:0] din_temp_1;  // ufix10
  wire cmp1;  // ufix1
  wire [4:0] Root_1;  // ufix5
  wire [4:0] currentRoot2_p;  // ufix5
  wire [9:0] Root_Square4_temp0;  // ufix10
  wire [9:0] Root_Square1;  // ufix10
  wire [9:0] currentRoot_Square2_p;  // ufix10
  wire [1:0] constant_02;  // ufix2
  wire [11:0] prevRoot_Square_extend2;  // ufix12
  wire [1:0] constant_02_1;  // ufix2
  wire [6:0] prevRoot_extend2;  // ufix7
  wire [12:0] adder_add_temp_1;  // ufix13
  wire [12:0] adder_4;  // ufix13
  wire [12:0] adder_5;  // ufix13
  wire [11:0] Root_Square5_temp1;  // ufix12
  wire [63:0] resizedin2_p;  // ufix64
  wire [11:0] din_temp_2;  // ufix12
  wire cmp2;  // ufix1
  wire [5:0] Root_2;  // ufix6
  wire [5:0] currentRoot3_p;  // ufix6
  wire [11:0] Root_Square5_temp0;  // ufix12
  wire [11:0] Root_Square2;  // ufix12
  wire [11:0] currentRoot_Square3_p;  // ufix12
  wire [1:0] constant_03;  // ufix2
  wire [13:0] prevRoot_Square_extend3;  // ufix14
  wire [1:0] constant_03_1;  // ufix2
  wire [7:0] prevRoot_extend3;  // ufix8
  wire [14:0] adder_add_temp_2;  // ufix15
  wire [14:0] adder_7;  // ufix15
  wire [14:0] adder_8;  // ufix15
  wire [13:0] Root_Square6_temp1;  // ufix14
  wire [63:0] resizedin3_p;  // ufix64
  wire [13:0] din_temp_3;  // ufix14
  wire cmp3;  // ufix1
  wire [6:0] Root_3;  // ufix7
  wire [6:0] currentRoot4_p;  // ufix7
  wire [13:0] Root_Square6_temp0;  // ufix14
  wire [13:0] Root_Square3;  // ufix14
  wire [13:0] currentRoot_Square4_p;  // ufix14
  wire [1:0] constant_04;  // ufix2
  wire [15:0] prevRoot_Square_extend4;  // ufix16
  wire [1:0] constant_04_1;  // ufix2
  wire [8:0] prevRoot_extend4;  // ufix9
  wire [16:0] adder_add_temp_3;  // ufix17
  wire [16:0] adder_10;  // ufix17
  wire [16:0] adder_11;  // ufix17
  wire [15:0] Root_Square7_temp1;  // ufix16
  wire [63:0] resizedin4_p;  // ufix64
  wire [15:0] din_temp_4;  // ufix16
  wire cmp4;  // ufix1
  wire [7:0] Root_4;  // ufix8
  wire [7:0] currentRoot5_p;  // ufix8
  wire [15:0] Root_Square7_temp0;  // ufix16
  wire [15:0] Root_Square4;  // ufix16
  wire [15:0] currentRoot_Square5_p;  // ufix16
  wire [1:0] constant_05;  // ufix2
  wire [17:0] prevRoot_Square_extend5;  // ufix18
  wire [1:0] constant_05_1;  // ufix2
  wire [9:0] prevRoot_extend5;  // ufix10
  wire [18:0] adder_add_temp_4;  // ufix19
  wire [18:0] adder_13;  // ufix19
  wire [18:0] adder_14;  // ufix19
  wire [17:0] Root_Square8_temp1;  // ufix18
  wire [63:0] resizedin5_p;  // ufix64
  wire [17:0] din_temp_5;  // ufix18
  wire cmp5;  // ufix1
  wire [8:0] Root_5;  // ufix9
  wire [8:0] currentRoot6_p;  // ufix9
  wire [17:0] Root_Square8_temp0;  // ufix18
  wire [17:0] Root_Square5;  // ufix18
  wire [17:0] currentRoot_Square6_p;  // ufix18
  wire [1:0] constant_06;  // ufix2
  wire [19:0] prevRoot_Square_extend6;  // ufix20
  wire [1:0] constant_06_1;  // ufix2
  wire [10:0] prevRoot_extend6;  // ufix11
  wire [20:0] adder_add_temp_5;  // ufix21
  wire [20:0] adder_16;  // ufix21
  wire [20:0] adder_17;  // ufix21
  wire [19:0] Root_Square9_temp1;  // ufix20
  wire [63:0] resizedin6_p;  // ufix64
  wire [19:0] din_temp_6;  // ufix20
  wire cmp6;  // ufix1
  wire [9:0] Root_6;  // ufix10
  wire [9:0] currentRoot7_p;  // ufix10
  wire [19:0] Root_Square9_temp0;  // ufix20
  wire [19:0] Root_Square6;  // ufix20
  wire [19:0] currentRoot_Square7_p;  // ufix20
  wire [1:0] constant_07;  // ufix2
  wire [21:0] prevRoot_Square_extend7;  // ufix22
  wire [1:0] constant_07_1;  // ufix2
  wire [11:0] prevRoot_extend7;  // ufix12
  wire [22:0] adder_add_temp_6;  // ufix23
  wire [22:0] adder_19;  // ufix23
  wire [22:0] adder_20;  // ufix23
  wire [21:0] Root_Square10_temp1;  // ufix22
  wire [63:0] resizedin7_p;  // ufix64
  wire [21:0] din_temp_7;  // ufix22
  wire cmp7;  // ufix1
  wire [10:0] Root_7;  // ufix11
  wire [10:0] currentRoot8_p;  // ufix11
  wire [21:0] Root_Square10_temp0;  // ufix22
  wire [21:0] Root_Square7;  // ufix22
  wire [21:0] currentRoot_Square8_p;  // ufix22
  wire [1:0] constant_08;  // ufix2
  wire [23:0] prevRoot_Square_extend8;  // ufix24
  wire [1:0] constant_08_1;  // ufix2
  wire [12:0] prevRoot_extend8;  // ufix13
  wire [24:0] adder_add_temp_7;  // ufix25
  wire [24:0] adder_22;  // ufix25
  wire [24:0] adder_23;  // ufix25
  wire [23:0] Root_Square11_temp1;  // ufix24
  wire [63:0] resizedin8_p;  // ufix64
  wire [23:0] din_temp_8;  // ufix24
  wire cmp8;  // ufix1
  wire [11:0] Root_8;  // ufix12
  wire [11:0] currentRoot9_p;  // ufix12
  wire [23:0] Root_Square11_temp0;  // ufix24
  wire [23:0] Root_Square8;  // ufix24
  wire [23:0] currentRoot_Square9_p;  // ufix24
  wire [1:0] constant_09;  // ufix2
  wire [25:0] prevRoot_Square_extend9;  // ufix26
  wire [1:0] constant_09_1;  // ufix2
  wire [13:0] prevRoot_extend9;  // ufix14
  wire [26:0] adder_add_temp_8;  // ufix27
  wire [26:0] adder_25;  // ufix27
  wire [26:0] adder_26;  // ufix27
  wire [25:0] Root_Square12_temp1;  // ufix26
  wire [63:0] resizedin9_p;  // ufix64
  wire [25:0] din_temp_9;  // ufix26
  wire cmp9;  // ufix1
  wire [12:0] Root_9;  // ufix13
  wire [12:0] currentRoot10_p;  // ufix13
  wire [25:0] Root_Square12_temp0;  // ufix26
  wire [25:0] Root_Square9;  // ufix26
  wire [25:0] currentRoot_Square10_p;  // ufix26
  wire [1:0] constant_010;  // ufix2
  wire [27:0] prevRoot_Square_extend10;  // ufix28
  wire [1:0] constant_010_1;  // ufix2
  wire [14:0] prevRoot_extend10;  // ufix15
  wire [28:0] adder_add_temp_9;  // ufix29
  wire [28:0] adder_28;  // ufix29
  wire [28:0] adder_29;  // ufix29
  wire [27:0] Root_Square13_temp1;  // ufix28
  wire [63:0] resizedin10_p;  // ufix64
  wire [27:0] din_temp_10;  // ufix28
  wire cmp10;  // ufix1
  wire [13:0] Root_10;  // ufix14
  wire [13:0] currentRoot11_p;  // ufix14
  wire [27:0] Root_Square13_temp0;  // ufix28
  wire [27:0] Root_Square10;  // ufix28
  wire [27:0] currentRoot_Square11_p;  // ufix28
  wire [1:0] constant_011;  // ufix2
  wire [29:0] prevRoot_Square_extend11;  // ufix30
  wire [1:0] constant_011_1;  // ufix2
  wire [15:0] prevRoot_extend11;  // ufix16
  wire [30:0] adder_add_temp_10;  // ufix31
  wire [30:0] adder_31;  // ufix31
  wire [30:0] adder_32;  // ufix31
  wire [29:0] Root_Square14_temp1;  // ufix30
  wire [63:0] resizedin11_p;  // ufix64
  wire [29:0] din_temp_11;  // ufix30
  wire cmp11;  // ufix1
  wire [14:0] Root_11;  // ufix15
  wire [14:0] currentRoot12_p;  // ufix15
  wire [29:0] Root_Square14_temp0;  // ufix30
  wire [29:0] Root_Square11;  // ufix30
  wire [29:0] currentRoot_Square12_p;  // ufix30
  wire [1:0] constant_012;  // ufix2
  wire [31:0] prevRoot_Square_extend12;  // ufix32
  wire [1:0] constant_012_1;  // ufix2
  wire [16:0] prevRoot_extend12;  // ufix17
  wire [32:0] adder_add_temp_11;  // ufix33
  wire [32:0] adder_34;  // ufix33
  wire [32:0] adder_35;  // ufix33
  wire [31:0] Root_Square15_temp1;  // ufix32
  wire [63:0] resizedin12_p;  // ufix64
  wire [31:0] din_temp_12;  // ufix32
  wire cmp12;  // ufix1
  wire [15:0] Root_12;  // ufix16
  wire [15:0] currentRoot13_p;  // ufix16
  wire [31:0] Root_Square15_temp0;  // ufix32
  wire [31:0] Root_Square12;  // ufix32
  wire [31:0] currentRoot_Square13_p;  // ufix32
  wire [1:0] constant_013;  // ufix2
  wire [33:0] prevRoot_Square_extend13;  // ufix34
  wire [1:0] constant_013_1;  // ufix2
  wire [17:0] prevRoot_extend13;  // ufix18
  wire [34:0] adder_add_temp_12;  // ufix35
  wire [34:0] adder_37;  // ufix35
  wire [34:0] adder_38;  // ufix35
  wire [33:0] Root_Square16_temp1;  // ufix34
  wire [63:0] resizedin13_p;  // ufix64
  wire [33:0] din_temp_13;  // ufix34
  wire cmp13;  // ufix1
  wire [16:0] Root_13;  // ufix17
  wire [16:0] currentRoot14_p;  // ufix17
  wire [33:0] Root_Square16_temp0;  // ufix34
  wire [33:0] Root_Square13;  // ufix34
  wire [33:0] currentRoot_Square14_p;  // ufix34
  wire [1:0] constant_014;  // ufix2
  wire [35:0] prevRoot_Square_extend14;  // ufix36
  wire [1:0] constant_014_1;  // ufix2
  wire [18:0] prevRoot_extend14;  // ufix19
  wire [36:0] adder_add_temp_13;  // ufix37
  wire [36:0] adder_40;  // ufix37
  wire [36:0] adder_41;  // ufix37
  wire [35:0] Root_Square17_temp1;  // ufix36
  wire [63:0] resizedin14_p;  // ufix64
  wire [35:0] din_temp_14;  // ufix36
  wire cmp14;  // ufix1
  wire [17:0] Root_14;  // ufix18
  wire [17:0] currentRoot15_p;  // ufix18
  wire [35:0] Root_Square17_temp0;  // ufix36
  wire [35:0] Root_Square14;  // ufix36
  wire [35:0] currentRoot_Square15_p;  // ufix36
  wire [1:0] constant_015;  // ufix2
  wire [37:0] prevRoot_Square_extend15;  // ufix38
  wire [1:0] constant_015_1;  // ufix2
  wire [19:0] prevRoot_extend15;  // ufix20
  wire [38:0] adder_add_temp_14;  // ufix39
  wire [38:0] adder_43;  // ufix39
  wire [38:0] adder_44;  // ufix39
  wire [37:0] Root_Square18_temp1;  // ufix38
  wire [63:0] resizedin15_p;  // ufix64
  wire [37:0] din_temp_15;  // ufix38
  wire cmp15;  // ufix1
  wire [18:0] Root_15;  // ufix19
  wire [18:0] currentRoot16_p;  // ufix19
  wire [37:0] Root_Square18_temp0;  // ufix38
  wire [37:0] Root_Square15;  // ufix38
  wire [37:0] currentRoot_Square16_p;  // ufix38
  wire [1:0] constant_016;  // ufix2
  wire [39:0] prevRoot_Square_extend16;  // ufix40
  wire [1:0] constant_016_1;  // ufix2
  wire [20:0] prevRoot_extend16;  // ufix21
  wire [40:0] adder_add_temp_15;  // ufix41
  wire [40:0] adder_46;  // ufix41
  wire [40:0] adder_47;  // ufix41
  wire [39:0] Root_Square19_temp1;  // ufix40
  wire [63:0] resizedin16_p;  // ufix64
  wire [39:0] din_temp_16;  // ufix40
  wire cmp16;  // ufix1
  wire [19:0] Root_16;  // ufix20
  wire [19:0] currentRoot17_p;  // ufix20
  wire [39:0] Root_Square19_temp0;  // ufix40
  wire [39:0] Root_Square16;  // ufix40
  wire [39:0] currentRoot_Square17_p;  // ufix40
  wire [1:0] constant_017;  // ufix2
  wire [41:0] prevRoot_Square_extend17;  // ufix42
  wire [1:0] constant_017_1;  // ufix2
  wire [21:0] prevRoot_extend17;  // ufix22
  wire [42:0] adder_add_temp_16;  // ufix43
  wire [42:0] adder_49;  // ufix43
  wire [42:0] adder_50;  // ufix43
  wire [41:0] Root_Square20_temp1;  // ufix42
  wire [63:0] resizedin17_p;  // ufix64
  wire [41:0] din_temp_17;  // ufix42
  wire cmp17;  // ufix1
  wire [20:0] Root_17;  // ufix21
  wire [20:0] currentRoot18_p;  // ufix21
  wire [41:0] Root_Square20_temp0;  // ufix42
  wire [41:0] Root_Square17;  // ufix42
  wire [41:0] currentRoot_Square18_p;  // ufix42
  wire [1:0] constant_018;  // ufix2
  wire [43:0] prevRoot_Square_extend18;  // ufix44
  wire [1:0] constant_018_1;  // ufix2
  wire [22:0] prevRoot_extend18;  // ufix23
  wire [44:0] adder_add_temp_17;  // ufix45
  wire [44:0] adder_52;  // ufix45
  wire [44:0] adder_53;  // ufix45
  wire [43:0] Root_Square21_temp1;  // ufix44
  wire [63:0] resizedin18_p;  // ufix64
  wire [43:0] din_temp_18;  // ufix44
  wire cmp18;  // ufix1
  wire [21:0] Root_18;  // ufix22
  wire [21:0] currentRoot19_p;  // ufix22
  wire [43:0] Root_Square21_temp0;  // ufix44
  wire [43:0] Root_Square18;  // ufix44
  wire [43:0] currentRoot_Square19_p;  // ufix44
  wire [1:0] constant_019;  // ufix2
  wire [45:0] prevRoot_Square_extend19;  // ufix46
  wire [1:0] constant_019_1;  // ufix2
  wire [23:0] prevRoot_extend19;  // ufix24
  wire [46:0] adder_add_temp_18;  // ufix47
  wire [46:0] adder_55;  // ufix47
  wire [46:0] adder_56;  // ufix47
  wire [45:0] Root_Square22_temp1;  // ufix46
  wire [63:0] resizedin19_p;  // ufix64
  wire [45:0] din_temp_19;  // ufix46
  wire cmp19;  // ufix1
  wire [22:0] Root_19;  // ufix23
  wire [22:0] currentRoot20_p;  // ufix23
  wire [45:0] Root_Square22_temp0;  // ufix46
  wire [45:0] Root_Square19;  // ufix46
  wire [45:0] currentRoot_Square20_p;  // ufix46
  wire [1:0] constant_020;  // ufix2
  wire [47:0] prevRoot_Square_extend20;  // ufix48
  wire [1:0] constant_020_1;  // ufix2
  wire [24:0] prevRoot_extend20;  // ufix25
  wire [48:0] adder_add_temp_19;  // ufix49
  wire [48:0] adder_58;  // ufix49
  wire [48:0] adder_59;  // ufix49
  wire [47:0] Root_Square23_temp1;  // ufix48
  wire [63:0] resizedin20_p;  // ufix64
  wire [47:0] din_temp_20;  // ufix48
  wire cmp20;  // ufix1
  wire [23:0] Root_20;  // ufix24
  wire [23:0] currentRoot21_p;  // ufix24
  wire [47:0] Root_Square23_temp0;  // ufix48
  wire [47:0] Root_Square20;  // ufix48
  wire [47:0] currentRoot_Square21_p;  // ufix48
  wire [1:0] constant_021;  // ufix2
  wire [49:0] prevRoot_Square_extend21;  // ufix50
  wire [1:0] constant_021_1;  // ufix2
  wire [25:0] prevRoot_extend21;  // ufix26
  wire [50:0] adder_add_temp_20;  // ufix51
  wire [50:0] adder_61;  // ufix51
  wire [50:0] adder_62;  // ufix51
  wire [49:0] Root_Square24_temp1;  // ufix50
  wire [63:0] resizedin21_p;  // ufix64
  wire [49:0] din_temp_21;  // ufix50
  wire cmp21;  // ufix1
  wire [24:0] Root_21;  // ufix25
  wire [24:0] currentRoot22_p;  // ufix25
  wire [49:0] Root_Square24_temp0;  // ufix50
  wire [49:0] Root_Square21;  // ufix50
  wire [49:0] currentRoot_Square22_p;  // ufix50
  wire [1:0] constant_022;  // ufix2
  wire [51:0] prevRoot_Square_extend22;  // ufix52
  wire [1:0] constant_022_1;  // ufix2
  wire [26:0] prevRoot_extend22;  // ufix27
  wire [52:0] adder_add_temp_21;  // ufix53
  wire [52:0] adder_64;  // ufix53
  wire [52:0] adder_65;  // ufix53
  wire [51:0] Root_Square25_temp1;  // ufix52
  wire [63:0] resizedin22_p;  // ufix64
  wire [51:0] din_temp_22;  // ufix52
  wire cmp22;  // ufix1
  wire [25:0] Root_22;  // ufix26
  wire [25:0] currentRoot23_p;  // ufix26
  wire [51:0] Root_Square25_temp0;  // ufix52
  wire [51:0] Root_Square22;  // ufix52
  wire [51:0] currentRoot_Square23_p;  // ufix52
  wire [1:0] constant_023;  // ufix2
  wire [53:0] prevRoot_Square_extend23;  // ufix54
  wire [1:0] constant_023_1;  // ufix2
  wire [27:0] prevRoot_extend23;  // ufix28
  wire [54:0] adder_add_temp_22;  // ufix55
  wire [54:0] adder_67;  // ufix55
  wire [54:0] adder_68;  // ufix55
  wire [53:0] Root_Square26_temp1;  // ufix54
  wire [63:0] resizedin23_p;  // ufix64
  wire [53:0] din_temp_23;  // ufix54
  wire cmp23;  // ufix1
  wire [26:0] Root_23;  // ufix27
  wire [26:0] currentRoot24_p;  // ufix27
  wire [53:0] Root_Square26_temp0;  // ufix54
  wire [53:0] Root_Square23;  // ufix54
  wire [53:0] currentRoot_Square24_p;  // ufix54
  wire [1:0] constant_024;  // ufix2
  wire [55:0] prevRoot_Square_extend24;  // ufix56
  wire [1:0] constant_024_1;  // ufix2
  wire [28:0] prevRoot_extend24;  // ufix29
  wire [56:0] adder_add_temp_23;  // ufix57
  wire [56:0] adder_70;  // ufix57
  wire [56:0] adder_71;  // ufix57
  wire [55:0] Root_Square27_temp1;  // ufix56
  wire [63:0] resizedin24_p;  // ufix64
  wire [55:0] din_temp_24;  // ufix56
  wire cmp24;  // ufix1
  wire [27:0] Root_24;  // ufix28
  wire [27:0] currentRoot25_p;  // ufix28
  wire [55:0] Root_Square27_temp0;  // ufix56
  wire [55:0] Root_Square24;  // ufix56
  wire [55:0] currentRoot_Square25_p;  // ufix56
  wire [1:0] constant_025;  // ufix2
  wire [57:0] prevRoot_Square_extend25;  // ufix58
  wire [1:0] constant_025_1;  // ufix2
  wire [29:0] prevRoot_extend25;  // ufix30
  wire [58:0] adder_add_temp_24;  // ufix59
  wire [58:0] adder_73;  // ufix59
  wire [58:0] adder_74;  // ufix59
  wire [57:0] Root_Square28_temp1;  // ufix58
  wire [63:0] resizedin25_p;  // ufix64
  wire [57:0] din_temp_25;  // ufix58
  wire cmp25;  // ufix1
  wire [28:0] Root_25;  // ufix29
  wire [28:0] currentRoot26_p;  // ufix29
  wire [28:0] prevRoot_p_2;  // ufix29
  wire signed [31:0] outdata_1;  // sfix32_En20

  // Sqrt Implementation using Shift


  assign Root_Square3_temp1 = 8'b00000001;

  assign resizedin = (din[31] == 1'b1 ? 64'h0000000000000000 :
              {{12{din[31]}}, {din, 20'b00000000000000000000}});

  assign resizedin_temp = resizedin;

  assign din_temp_0 = resizedin_temp[57:50];

  assign cmp0 = Root_Square3_temp1 <= din_temp_0;

  assign root_0_temp0 = 4'b0000;

  assign root_0_temp1 = 4'b0001;

  assign Root_0 = (cmp0 == 1'b0 ? root_0_temp0 :
              root_0_temp1);

  assign currentRoot1_p = Root_0;

  assign Root_Square3_temp0 = 8'b00000000;

  assign Root_Square0 = (cmp0 == 1'b0 ? Root_Square3_temp0 :
              Root_Square3_temp1);

  assign currentRoot_Square1_p = Root_Square0;

  assign constant_01 = 2'b01;

  assign prevRoot_Square_extend1 = {currentRoot_Square1_p, constant_01};

  assign constant_01_1 = 2'b00;

  assign prevRoot_extend1 = {currentRoot1_p, constant_01_1};

  assign adder_1 = {1'b0, prevRoot_Square_extend1};
  assign adder_2 = {5'b0, prevRoot_extend1};
  assign adder_add_temp = adder_1 + adder_2;
  assign Root_Square4_temp1 = (adder_add_temp[10] != 1'b0 ? 10'b1111111111 :
              adder_add_temp[9:0]);

  assign resizedin1_p = resizedin_temp;

  assign din_temp_1 = resizedin1_p[57:48];

  assign cmp1 = Root_Square4_temp1 <= din_temp_1;

  assign Root_1 = {currentRoot1_p, cmp1};

  assign currentRoot2_p = Root_1;

  assign Root_Square4_temp0 = {currentRoot_Square1_p, constant_01_1};

  assign Root_Square1 = (cmp1 == 1'b0 ? Root_Square4_temp0 :
              Root_Square4_temp1);

  assign currentRoot_Square2_p = Root_Square1;

  assign constant_02 = 2'b01;

  assign prevRoot_Square_extend2 = {currentRoot_Square2_p, constant_02};

  assign constant_02_1 = 2'b00;

  assign prevRoot_extend2 = {currentRoot2_p, constant_02_1};

  assign adder_4 = {1'b0, prevRoot_Square_extend2};
  assign adder_5 = {6'b0, prevRoot_extend2};
  assign adder_add_temp_1 = adder_4 + adder_5;
  assign Root_Square5_temp1 = (adder_add_temp_1[12] != 1'b0 ? 12'b111111111111 :
              adder_add_temp_1[11:0]);

  assign resizedin2_p = resizedin1_p;

  assign din_temp_2 = resizedin2_p[57:46];

  assign cmp2 = Root_Square5_temp1 <= din_temp_2;

  assign Root_2 = {currentRoot2_p, cmp2};

  assign currentRoot3_p = Root_2;

  assign Root_Square5_temp0 = {currentRoot_Square2_p, constant_02_1};

  assign Root_Square2 = (cmp2 == 1'b0 ? Root_Square5_temp0 :
              Root_Square5_temp1);

  assign currentRoot_Square3_p = Root_Square2;

  assign constant_03 = 2'b01;

  assign prevRoot_Square_extend3 = {currentRoot_Square3_p, constant_03};

  assign constant_03_1 = 2'b00;

  assign prevRoot_extend3 = {currentRoot3_p, constant_03_1};

  assign adder_7 = {1'b0, prevRoot_Square_extend3};
  assign adder_8 = {7'b0, prevRoot_extend3};
  assign adder_add_temp_2 = adder_7 + adder_8;
  assign Root_Square6_temp1 = (adder_add_temp_2[14] != 1'b0 ? 14'b11111111111111 :
              adder_add_temp_2[13:0]);

  assign resizedin3_p = resizedin2_p;

  assign din_temp_3 = resizedin3_p[57:44];

  assign cmp3 = Root_Square6_temp1 <= din_temp_3;

  assign Root_3 = {currentRoot3_p, cmp3};

  assign currentRoot4_p = Root_3;

  assign Root_Square6_temp0 = {currentRoot_Square3_p, constant_03_1};

  assign Root_Square3 = (cmp3 == 1'b0 ? Root_Square6_temp0 :
              Root_Square6_temp1);

  assign currentRoot_Square4_p = Root_Square3;

  assign constant_04 = 2'b01;

  assign prevRoot_Square_extend4 = {currentRoot_Square4_p, constant_04};

  assign constant_04_1 = 2'b00;

  assign prevRoot_extend4 = {currentRoot4_p, constant_04_1};

  assign adder_10 = {1'b0, prevRoot_Square_extend4};
  assign adder_11 = {8'b0, prevRoot_extend4};
  assign adder_add_temp_3 = adder_10 + adder_11;
  assign Root_Square7_temp1 = (adder_add_temp_3[16] != 1'b0 ? 16'b1111111111111111 :
              adder_add_temp_3[15:0]);

  assign resizedin4_p = resizedin3_p;

  assign din_temp_4 = resizedin4_p[57:42];

  assign cmp4 = Root_Square7_temp1 <= din_temp_4;

  assign Root_4 = {currentRoot4_p, cmp4};

  assign currentRoot5_p = Root_4;

  assign Root_Square7_temp0 = {currentRoot_Square4_p, constant_04_1};

  assign Root_Square4 = (cmp4 == 1'b0 ? Root_Square7_temp0 :
              Root_Square7_temp1);

  assign currentRoot_Square5_p = Root_Square4;

  assign constant_05 = 2'b01;

  assign prevRoot_Square_extend5 = {currentRoot_Square5_p, constant_05};

  assign constant_05_1 = 2'b00;

  assign prevRoot_extend5 = {currentRoot5_p, constant_05_1};

  assign adder_13 = {1'b0, prevRoot_Square_extend5};
  assign adder_14 = {9'b0, prevRoot_extend5};
  assign adder_add_temp_4 = adder_13 + adder_14;
  assign Root_Square8_temp1 = (adder_add_temp_4[18] != 1'b0 ? 18'b111111111111111111 :
              adder_add_temp_4[17:0]);

  assign resizedin5_p = resizedin4_p;

  assign din_temp_5 = resizedin5_p[57:40];

  assign cmp5 = Root_Square8_temp1 <= din_temp_5;

  assign Root_5 = {currentRoot5_p, cmp5};

  assign currentRoot6_p = Root_5;

  assign Root_Square8_temp0 = {currentRoot_Square5_p, constant_05_1};

  assign Root_Square5 = (cmp5 == 1'b0 ? Root_Square8_temp0 :
              Root_Square8_temp1);

  assign currentRoot_Square6_p = Root_Square5;

  assign constant_06 = 2'b01;

  assign prevRoot_Square_extend6 = {currentRoot_Square6_p, constant_06};

  assign constant_06_1 = 2'b00;

  assign prevRoot_extend6 = {currentRoot6_p, constant_06_1};

  assign adder_16 = {1'b0, prevRoot_Square_extend6};
  assign adder_17 = {10'b0, prevRoot_extend6};
  assign adder_add_temp_5 = adder_16 + adder_17;
  assign Root_Square9_temp1 = (adder_add_temp_5[20] != 1'b0 ? 20'b11111111111111111111 :
              adder_add_temp_5[19:0]);

  assign resizedin6_p = resizedin5_p;

  assign din_temp_6 = resizedin6_p[57:38];

  assign cmp6 = Root_Square9_temp1 <= din_temp_6;

  assign Root_6 = {currentRoot6_p, cmp6};

  assign currentRoot7_p = Root_6;

  assign Root_Square9_temp0 = {currentRoot_Square6_p, constant_06_1};

  assign Root_Square6 = (cmp6 == 1'b0 ? Root_Square9_temp0 :
              Root_Square9_temp1);

  assign currentRoot_Square7_p = Root_Square6;

  assign constant_07 = 2'b01;

  assign prevRoot_Square_extend7 = {currentRoot_Square7_p, constant_07};

  assign constant_07_1 = 2'b00;

  assign prevRoot_extend7 = {currentRoot7_p, constant_07_1};

  assign adder_19 = {1'b0, prevRoot_Square_extend7};
  assign adder_20 = {11'b0, prevRoot_extend7};
  assign adder_add_temp_6 = adder_19 + adder_20;
  assign Root_Square10_temp1 = (adder_add_temp_6[22] != 1'b0 ? 22'b1111111111111111111111 :
              adder_add_temp_6[21:0]);

  assign resizedin7_p = resizedin6_p;

  assign din_temp_7 = resizedin7_p[57:36];

  assign cmp7 = Root_Square10_temp1 <= din_temp_7;

  assign Root_7 = {currentRoot7_p, cmp7};

  assign currentRoot8_p = Root_7;

  assign Root_Square10_temp0 = {currentRoot_Square7_p, constant_07_1};

  assign Root_Square7 = (cmp7 == 1'b0 ? Root_Square10_temp0 :
              Root_Square10_temp1);

  assign currentRoot_Square8_p = Root_Square7;

  assign constant_08 = 2'b01;

  assign prevRoot_Square_extend8 = {currentRoot_Square8_p, constant_08};

  assign constant_08_1 = 2'b00;

  assign prevRoot_extend8 = {currentRoot8_p, constant_08_1};

  assign adder_22 = {1'b0, prevRoot_Square_extend8};
  assign adder_23 = {12'b0, prevRoot_extend8};
  assign adder_add_temp_7 = adder_22 + adder_23;
  assign Root_Square11_temp1 = (adder_add_temp_7[24] != 1'b0 ? 24'b111111111111111111111111 :
              adder_add_temp_7[23:0]);

  assign resizedin8_p = resizedin7_p;

  assign din_temp_8 = resizedin8_p[57:34];

  assign cmp8 = Root_Square11_temp1 <= din_temp_8;

  assign Root_8 = {currentRoot8_p, cmp8};

  assign currentRoot9_p = Root_8;

  assign Root_Square11_temp0 = {currentRoot_Square8_p, constant_08_1};

  assign Root_Square8 = (cmp8 == 1'b0 ? Root_Square11_temp0 :
              Root_Square11_temp1);

  assign currentRoot_Square9_p = Root_Square8;

  assign constant_09 = 2'b01;

  assign prevRoot_Square_extend9 = {currentRoot_Square9_p, constant_09};

  assign constant_09_1 = 2'b00;

  assign prevRoot_extend9 = {currentRoot9_p, constant_09_1};

  assign adder_25 = {1'b0, prevRoot_Square_extend9};
  assign adder_26 = {13'b0, prevRoot_extend9};
  assign adder_add_temp_8 = adder_25 + adder_26;
  assign Root_Square12_temp1 = (adder_add_temp_8[26] != 1'b0 ? 26'b11111111111111111111111111 :
              adder_add_temp_8[25:0]);

  assign resizedin9_p = resizedin8_p;

  assign din_temp_9 = resizedin9_p[57:32];

  assign cmp9 = Root_Square12_temp1 <= din_temp_9;

  assign Root_9 = {currentRoot9_p, cmp9};

  assign currentRoot10_p = Root_9;

  assign Root_Square12_temp0 = {currentRoot_Square9_p, constant_09_1};

  assign Root_Square9 = (cmp9 == 1'b0 ? Root_Square12_temp0 :
              Root_Square12_temp1);

  assign currentRoot_Square10_p = Root_Square9;

  assign constant_010 = 2'b01;

  assign prevRoot_Square_extend10 = {currentRoot_Square10_p, constant_010};

  assign constant_010_1 = 2'b00;

  assign prevRoot_extend10 = {currentRoot10_p, constant_010_1};

  assign adder_28 = {1'b0, prevRoot_Square_extend10};
  assign adder_29 = {14'b0, prevRoot_extend10};
  assign adder_add_temp_9 = adder_28 + adder_29;
  assign Root_Square13_temp1 = (adder_add_temp_9[28] != 1'b0 ? 28'b1111111111111111111111111111 :
              adder_add_temp_9[27:0]);

  assign resizedin10_p = resizedin9_p;

  assign din_temp_10 = resizedin10_p[57:30];

  assign cmp10 = Root_Square13_temp1 <= din_temp_10;

  assign Root_10 = {currentRoot10_p, cmp10};

  assign currentRoot11_p = Root_10;

  assign Root_Square13_temp0 = {currentRoot_Square10_p, constant_010_1};

  assign Root_Square10 = (cmp10 == 1'b0 ? Root_Square13_temp0 :
              Root_Square13_temp1);

  assign currentRoot_Square11_p = Root_Square10;

  assign constant_011 = 2'b01;

  assign prevRoot_Square_extend11 = {currentRoot_Square11_p, constant_011};

  assign constant_011_1 = 2'b00;

  assign prevRoot_extend11 = {currentRoot11_p, constant_011_1};

  assign adder_31 = {1'b0, prevRoot_Square_extend11};
  assign adder_32 = {15'b0, prevRoot_extend11};
  assign adder_add_temp_10 = adder_31 + adder_32;
  assign Root_Square14_temp1 = (adder_add_temp_10[30] != 1'b0 ? 30'b111111111111111111111111111111 :
              adder_add_temp_10[29:0]);

  assign resizedin11_p = resizedin10_p;

  assign din_temp_11 = resizedin11_p[57:28];

  assign cmp11 = Root_Square14_temp1 <= din_temp_11;

  assign Root_11 = {currentRoot11_p, cmp11};

  assign currentRoot12_p = Root_11;

  assign Root_Square14_temp0 = {currentRoot_Square11_p, constant_011_1};

  assign Root_Square11 = (cmp11 == 1'b0 ? Root_Square14_temp0 :
              Root_Square14_temp1);

  assign currentRoot_Square12_p = Root_Square11;

  assign constant_012 = 2'b01;

  assign prevRoot_Square_extend12 = {currentRoot_Square12_p, constant_012};

  assign constant_012_1 = 2'b00;

  assign prevRoot_extend12 = {currentRoot12_p, constant_012_1};

  assign adder_34 = {1'b0, prevRoot_Square_extend12};
  assign adder_35 = {16'b0, prevRoot_extend12};
  assign adder_add_temp_11 = adder_34 + adder_35;
  assign Root_Square15_temp1 = (adder_add_temp_11[32] != 1'b0 ? 32'b11111111111111111111111111111111 :
              adder_add_temp_11[31:0]);

  assign resizedin12_p = resizedin11_p;

  assign din_temp_12 = resizedin12_p[57:26];

  assign cmp12 = Root_Square15_temp1 <= din_temp_12;

  assign Root_12 = {currentRoot12_p, cmp12};

  assign currentRoot13_p = Root_12;

  assign Root_Square15_temp0 = {currentRoot_Square12_p, constant_012_1};

  assign Root_Square12 = (cmp12 == 1'b0 ? Root_Square15_temp0 :
              Root_Square15_temp1);

  assign currentRoot_Square13_p = Root_Square12;

  assign constant_013 = 2'b01;

  assign prevRoot_Square_extend13 = {currentRoot_Square13_p, constant_013};

  assign constant_013_1 = 2'b00;

  assign prevRoot_extend13 = {currentRoot13_p, constant_013_1};

  assign adder_37 = {1'b0, prevRoot_Square_extend13};
  assign adder_38 = {17'b0, prevRoot_extend13};
  assign adder_add_temp_12 = adder_37 + adder_38;
  assign Root_Square16_temp1 = (adder_add_temp_12[34] != 1'b0 ? 34'h3FFFFFFFF :
              adder_add_temp_12[33:0]);

  assign resizedin13_p = resizedin12_p;

  assign din_temp_13 = resizedin13_p[57:24];

  assign cmp13 = Root_Square16_temp1 <= din_temp_13;

  assign Root_13 = {currentRoot13_p, cmp13};

  assign currentRoot14_p = Root_13;

  assign Root_Square16_temp0 = {currentRoot_Square13_p, constant_013_1};

  assign Root_Square13 = (cmp13 == 1'b0 ? Root_Square16_temp0 :
              Root_Square16_temp1);

  assign currentRoot_Square14_p = Root_Square13;

  assign constant_014 = 2'b01;

  assign prevRoot_Square_extend14 = {currentRoot_Square14_p, constant_014};

  assign constant_014_1 = 2'b00;

  assign prevRoot_extend14 = {currentRoot14_p, constant_014_1};

  assign adder_40 = {1'b0, prevRoot_Square_extend14};
  assign adder_41 = {18'b0, prevRoot_extend14};
  assign adder_add_temp_13 = adder_40 + adder_41;
  assign Root_Square17_temp1 = (adder_add_temp_13[36] != 1'b0 ? 36'hFFFFFFFFF :
              adder_add_temp_13[35:0]);

  assign resizedin14_p = resizedin13_p;

  assign din_temp_14 = resizedin14_p[57:22];

  assign cmp14 = Root_Square17_temp1 <= din_temp_14;

  assign Root_14 = {currentRoot14_p, cmp14};

  assign currentRoot15_p = Root_14;

  assign Root_Square17_temp0 = {currentRoot_Square14_p, constant_014_1};

  assign Root_Square14 = (cmp14 == 1'b0 ? Root_Square17_temp0 :
              Root_Square17_temp1);

  assign currentRoot_Square15_p = Root_Square14;

  assign constant_015 = 2'b01;

  assign prevRoot_Square_extend15 = {currentRoot_Square15_p, constant_015};

  assign constant_015_1 = 2'b00;

  assign prevRoot_extend15 = {currentRoot15_p, constant_015_1};

  assign adder_43 = {1'b0, prevRoot_Square_extend15};
  assign adder_44 = {19'b0, prevRoot_extend15};
  assign adder_add_temp_14 = adder_43 + adder_44;
  assign Root_Square18_temp1 = (adder_add_temp_14[38] != 1'b0 ? 38'h3FFFFFFFFF :
              adder_add_temp_14[37:0]);

  assign resizedin15_p = resizedin14_p;

  assign din_temp_15 = resizedin15_p[57:20];

  assign cmp15 = Root_Square18_temp1 <= din_temp_15;

  assign Root_15 = {currentRoot15_p, cmp15};

  assign currentRoot16_p = Root_15;

  assign Root_Square18_temp0 = {currentRoot_Square15_p, constant_015_1};

  assign Root_Square15 = (cmp15 == 1'b0 ? Root_Square18_temp0 :
              Root_Square18_temp1);

  assign currentRoot_Square16_p = Root_Square15;

  assign constant_016 = 2'b01;

  assign prevRoot_Square_extend16 = {currentRoot_Square16_p, constant_016};

  assign constant_016_1 = 2'b00;

  assign prevRoot_extend16 = {currentRoot16_p, constant_016_1};

  assign adder_46 = {1'b0, prevRoot_Square_extend16};
  assign adder_47 = {20'b0, prevRoot_extend16};
  assign adder_add_temp_15 = adder_46 + adder_47;
  assign Root_Square19_temp1 = (adder_add_temp_15[40] != 1'b0 ? 40'hFFFFFFFFFF :
              adder_add_temp_15[39:0]);

  assign resizedin16_p = resizedin15_p;

  assign din_temp_16 = resizedin16_p[57:18];

  assign cmp16 = Root_Square19_temp1 <= din_temp_16;

  assign Root_16 = {currentRoot16_p, cmp16};

  assign currentRoot17_p = Root_16;

  assign Root_Square19_temp0 = {currentRoot_Square16_p, constant_016_1};

  assign Root_Square16 = (cmp16 == 1'b0 ? Root_Square19_temp0 :
              Root_Square19_temp1);

  assign currentRoot_Square17_p = Root_Square16;

  assign constant_017 = 2'b01;

  assign prevRoot_Square_extend17 = {currentRoot_Square17_p, constant_017};

  assign constant_017_1 = 2'b00;

  assign prevRoot_extend17 = {currentRoot17_p, constant_017_1};

  assign adder_49 = {1'b0, prevRoot_Square_extend17};
  assign adder_50 = {21'b0, prevRoot_extend17};
  assign adder_add_temp_16 = adder_49 + adder_50;
  assign Root_Square20_temp1 = (adder_add_temp_16[42] != 1'b0 ? 42'h3FFFFFFFFFF :
              adder_add_temp_16[41:0]);

  assign resizedin17_p = resizedin16_p;

  assign din_temp_17 = resizedin17_p[57:16];

  assign cmp17 = Root_Square20_temp1 <= din_temp_17;

  assign Root_17 = {currentRoot17_p, cmp17};

  assign currentRoot18_p = Root_17;

  assign Root_Square20_temp0 = {currentRoot_Square17_p, constant_017_1};

  assign Root_Square17 = (cmp17 == 1'b0 ? Root_Square20_temp0 :
              Root_Square20_temp1);

  assign currentRoot_Square18_p = Root_Square17;

  assign constant_018 = 2'b01;

  assign prevRoot_Square_extend18 = {currentRoot_Square18_p, constant_018};

  assign constant_018_1 = 2'b00;

  assign prevRoot_extend18 = {currentRoot18_p, constant_018_1};

  assign adder_52 = {1'b0, prevRoot_Square_extend18};
  assign adder_53 = {22'b0, prevRoot_extend18};
  assign adder_add_temp_17 = adder_52 + adder_53;
  assign Root_Square21_temp1 = (adder_add_temp_17[44] != 1'b0 ? 44'hFFFFFFFFFFF :
              adder_add_temp_17[43:0]);

  assign resizedin18_p = resizedin17_p;

  assign din_temp_18 = resizedin18_p[57:14];

  assign cmp18 = Root_Square21_temp1 <= din_temp_18;

  assign Root_18 = {currentRoot18_p, cmp18};

  assign currentRoot19_p = Root_18;

  assign Root_Square21_temp0 = {currentRoot_Square18_p, constant_018_1};

  assign Root_Square18 = (cmp18 == 1'b0 ? Root_Square21_temp0 :
              Root_Square21_temp1);

  assign currentRoot_Square19_p = Root_Square18;

  assign constant_019 = 2'b01;

  assign prevRoot_Square_extend19 = {currentRoot_Square19_p, constant_019};

  assign constant_019_1 = 2'b00;

  assign prevRoot_extend19 = {currentRoot19_p, constant_019_1};

  assign adder_55 = {1'b0, prevRoot_Square_extend19};
  assign adder_56 = {23'b0, prevRoot_extend19};
  assign adder_add_temp_18 = adder_55 + adder_56;
  assign Root_Square22_temp1 = (adder_add_temp_18[46] != 1'b0 ? 46'h3FFFFFFFFFFF :
              adder_add_temp_18[45:0]);

  assign resizedin19_p = resizedin18_p;

  assign din_temp_19 = resizedin19_p[57:12];

  assign cmp19 = Root_Square22_temp1 <= din_temp_19;

  assign Root_19 = {currentRoot19_p, cmp19};

  assign currentRoot20_p = Root_19;

  assign Root_Square22_temp0 = {currentRoot_Square19_p, constant_019_1};

  assign Root_Square19 = (cmp19 == 1'b0 ? Root_Square22_temp0 :
              Root_Square22_temp1);

  assign currentRoot_Square20_p = Root_Square19;

  assign constant_020 = 2'b01;

  assign prevRoot_Square_extend20 = {currentRoot_Square20_p, constant_020};

  assign constant_020_1 = 2'b00;

  assign prevRoot_extend20 = {currentRoot20_p, constant_020_1};

  assign adder_58 = {1'b0, prevRoot_Square_extend20};
  assign adder_59 = {24'b0, prevRoot_extend20};
  assign adder_add_temp_19 = adder_58 + adder_59;
  assign Root_Square23_temp1 = (adder_add_temp_19[48] != 1'b0 ? 48'hFFFFFFFFFFFF :
              adder_add_temp_19[47:0]);

  assign resizedin20_p = resizedin19_p;

  assign din_temp_20 = resizedin20_p[57:10];

  assign cmp20 = Root_Square23_temp1 <= din_temp_20;

  assign Root_20 = {currentRoot20_p, cmp20};

  assign currentRoot21_p = Root_20;

  assign Root_Square23_temp0 = {currentRoot_Square20_p, constant_020_1};

  assign Root_Square20 = (cmp20 == 1'b0 ? Root_Square23_temp0 :
              Root_Square23_temp1);

  assign currentRoot_Square21_p = Root_Square20;

  assign constant_021 = 2'b01;

  assign prevRoot_Square_extend21 = {currentRoot_Square21_p, constant_021};

  assign constant_021_1 = 2'b00;

  assign prevRoot_extend21 = {currentRoot21_p, constant_021_1};

  assign adder_61 = {1'b0, prevRoot_Square_extend21};
  assign adder_62 = {25'b0, prevRoot_extend21};
  assign adder_add_temp_20 = adder_61 + adder_62;
  assign Root_Square24_temp1 = (adder_add_temp_20[50] != 1'b0 ? 50'h3FFFFFFFFFFFF :
              adder_add_temp_20[49:0]);

  assign resizedin21_p = resizedin20_p;

  assign din_temp_21 = resizedin21_p[57:8];

  assign cmp21 = Root_Square24_temp1 <= din_temp_21;

  assign Root_21 = {currentRoot21_p, cmp21};

  assign currentRoot22_p = Root_21;

  assign Root_Square24_temp0 = {currentRoot_Square21_p, constant_021_1};

  assign Root_Square21 = (cmp21 == 1'b0 ? Root_Square24_temp0 :
              Root_Square24_temp1);

  assign currentRoot_Square22_p = Root_Square21;

  assign constant_022 = 2'b01;

  assign prevRoot_Square_extend22 = {currentRoot_Square22_p, constant_022};

  assign constant_022_1 = 2'b00;

  assign prevRoot_extend22 = {currentRoot22_p, constant_022_1};

  assign adder_64 = {1'b0, prevRoot_Square_extend22};
  assign adder_65 = {26'b0, prevRoot_extend22};
  assign adder_add_temp_21 = adder_64 + adder_65;
  assign Root_Square25_temp1 = (adder_add_temp_21[52] != 1'b0 ? 52'hFFFFFFFFFFFFF :
              adder_add_temp_21[51:0]);

  assign resizedin22_p = resizedin21_p;

  assign din_temp_22 = resizedin22_p[57:6];

  assign cmp22 = Root_Square25_temp1 <= din_temp_22;

  assign Root_22 = {currentRoot22_p, cmp22};

  assign currentRoot23_p = Root_22;

  assign Root_Square25_temp0 = {currentRoot_Square22_p, constant_022_1};

  assign Root_Square22 = (cmp22 == 1'b0 ? Root_Square25_temp0 :
              Root_Square25_temp1);

  assign currentRoot_Square23_p = Root_Square22;

  assign constant_023 = 2'b01;

  assign prevRoot_Square_extend23 = {currentRoot_Square23_p, constant_023};

  assign constant_023_1 = 2'b00;

  assign prevRoot_extend23 = {currentRoot23_p, constant_023_1};

  assign adder_67 = {1'b0, prevRoot_Square_extend23};
  assign adder_68 = {27'b0, prevRoot_extend23};
  assign adder_add_temp_22 = adder_67 + adder_68;
  assign Root_Square26_temp1 = (adder_add_temp_22[54] != 1'b0 ? 54'h3FFFFFFFFFFFFF :
              adder_add_temp_22[53:0]);

  assign resizedin23_p = resizedin22_p;

  assign din_temp_23 = resizedin23_p[57:4];

  assign cmp23 = Root_Square26_temp1 <= din_temp_23;

  assign Root_23 = {currentRoot23_p, cmp23};

  assign currentRoot24_p = Root_23;

  assign Root_Square26_temp0 = {currentRoot_Square23_p, constant_023_1};

  assign Root_Square23 = (cmp23 == 1'b0 ? Root_Square26_temp0 :
              Root_Square26_temp1);

  assign currentRoot_Square24_p = Root_Square23;

  assign constant_024 = 2'b01;

  assign prevRoot_Square_extend24 = {currentRoot_Square24_p, constant_024};

  assign constant_024_1 = 2'b00;

  assign prevRoot_extend24 = {currentRoot24_p, constant_024_1};

  assign adder_70 = {1'b0, prevRoot_Square_extend24};
  assign adder_71 = {28'b0, prevRoot_extend24};
  assign adder_add_temp_23 = adder_70 + adder_71;
  assign Root_Square27_temp1 = (adder_add_temp_23[56] != 1'b0 ? 56'hFFFFFFFFFFFFFF :
              adder_add_temp_23[55:0]);

  assign resizedin24_p = resizedin23_p;

  assign din_temp_24 = resizedin24_p[57:2];

  assign cmp24 = Root_Square27_temp1 <= din_temp_24;

  assign Root_24 = {currentRoot24_p, cmp24};

  assign currentRoot25_p = Root_24;

  assign Root_Square27_temp0 = {currentRoot_Square24_p, constant_024_1};

  assign Root_Square24 = (cmp24 == 1'b0 ? Root_Square27_temp0 :
              Root_Square27_temp1);

  assign currentRoot_Square25_p = Root_Square24;

  assign constant_025 = 2'b01;

  assign prevRoot_Square_extend25 = {currentRoot_Square25_p, constant_025};

  assign constant_025_1 = 2'b00;

  assign prevRoot_extend25 = {currentRoot25_p, constant_025_1};

  assign adder_73 = {1'b0, prevRoot_Square_extend25};
  assign adder_74 = {29'b0, prevRoot_extend25};
  assign adder_add_temp_24 = adder_73 + adder_74;
  assign Root_Square28_temp1 = (adder_add_temp_24[58] != 1'b0 ? 58'h3FFFFFFFFFFFFFF :
              adder_add_temp_24[57:0]);

  assign resizedin25_p = resizedin24_p;

  assign din_temp_25 = resizedin25_p[57:0];

  assign cmp25 = Root_Square28_temp1 <= din_temp_25;

  assign Root_25 = {currentRoot25_p, cmp25};

  assign currentRoot26_p = Root_25;


  assign prevRoot_p_2 = currentRoot26_p;

  assign outdata_1 = {3'b0, prevRoot_p_2};

  assign dout = outdata_1;

endmodule  // Sqrt

