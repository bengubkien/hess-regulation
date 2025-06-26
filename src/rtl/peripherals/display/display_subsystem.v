//======================================================================
//
// @file       display_subsystem.v
// @brief      Subsistema completo para la gestión y visualización de datos
//             en los displays de 7 segmentos.
//
// @author     Benjamín Gubkien
// @date       2025-06-24
//
//======================================================================

//======================================================================
// @module    display_subsystem
// @brief     Gestiona los displays de 7 segmentos para mostrar variables del sistema.
//
// @details
// Este módulo encapsula toda la lógica necesaria para la interfaz de visualización.
// Su función es seleccionar una de las ocho señales de datos de entrada,
// formatearla adecuadamente y controlar un conjunto de seis displays de 7
// segmentos para mostrar su valor numérico.
//
// El proceso se divide en los siguientes pasos:
// 1.  Selección de datos: Un multiplexor interno (`mux_display`) elige
//     una de las ocho señales de datos basándose en la entrada `display_select`.
// 2.  Formateo de datos: La señal seleccionada pasa por un formateador
//     (`abs_sign_extractor`) que la escala y extrae su valor absoluto y su signo.
// 3.  Decodificación a BCD: El valor absoluto formateado se convierte a dígitos
//     BCD para su visualización.
// 4.  Decodificación a 7 segmentos: Cada dígito BCD, junto con los caracteres
//     para el signo y la unidad, se convierte a su patrón de 7 segmentos
//     correspondiente a través de decodificadores individuales.
// 5.  Control de puntos decimales: La lógica controla la posición de los
//     puntos decimales para reflejar correctamente la magnitud del valor mostrado.
//
// @port      clk              				- Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      display_select   				- Entrada, 3-bit,  Señal de los switches (`SW[2:0]`) para seleccionar qué dato visualizar.
// @port      unit_select      				- Entrada, 1-bit,  Señal del switch (`SW[1]`) para seleccionar la unidad (A o V).
// @port      decimal_point_select        - Entrada, 1-bit,  Señal del switch (`SW[0]`) para controlar uno de los puntos decimales.
//
// @portgroup Entradas de Datos a Visualizar
// @port      data_0 a data_7 - Entrada, 32-bit, Buses de datos con los valores del sistema a visualizar (ej. corrientes, tensiones, referencias).
//
// @portgroup Salidas a Displays
// @port      display_hex_0 a display_hex_5 - Salida, 8-bit, Buses de salida para cada uno de los 6 displays de 7 segmentos. El bit 7 controla el punto decimal.
//======================================================================

`timescale 1ns / 1ps

module display_subsystem (

    // Entradas de control
    input       clk,
    input [2:0] display_select,
    input       unit_select,
    input       decimal_point_select,

    // Entrada de datos
    input signed [31:0] data_0,
    input signed [31:0] data_1,
    input signed [31:0] data_2,
    input signed [31:0] data_3,
    input signed [31:0] data_4,
    input signed [31:0] data_5,
    input signed [31:0] data_6,
    input signed [31:0] data_7,

    // Salidas a displays
    output [7:0] display_hex_0,
    output [7:0] display_hex_1,
    output [7:0] display_hex_2,
    output [7:0] display_hex_3,
    output [7:0] display_hex_4,
    output [7:0] display_hex_5
);

  // Señales internas
  wire signed [31:0] selected_data;  	// Dato seleccionado por el MUX.
  wire        [15:0] data_abs;  			// Valor absoluto del dato escalado.
  wire               data_sign;  		// Signo del dato (1 si >= 0).
  wire        [ 3:0] w_disp_sign_hex;  // Código hexadecimal para el display de signo.
  wire        [ 3:0] w_disp_unit_hex;  // Código hexadecimal para el display de unidad.

  //------------------------------------------------------------------
  // Lógica interna del subsistema
  //------------------------------------------------------------------

  // 1. Multiplexor para seleccionar la variable a visualizar.
  mux_display MUX_DISPLAY (
      .clk(clk),
      .select(i_display_select),
      .data_1(data_0),
      .data_2(data_1),
      .data_3(data_2),
      .data_4(data_3),
      .data_5(data_4),
      .data_6(data_5),
      .data_7(data_6),
      .data_8(data_7),
      .data_selected(w_selected_data)
  );

  // 2. Formatear el dato seleccionado (escalar, obtener absoluto y signo).
  abs_sign_extractor DATA_FORMATTER (
      .clk(clk),
      .data_signed(w_selected_data),
      .data_abs(w_abs_data),
      .data_sign(w_data_is_positive)
  );

  // 3. Generar los códigos hexadecimales para los displays de signo y unidad.
  // El signo es '-' si no es positivo, y se apaga en caso contrario.
  assign w_disp_sign_hex = (data_sign) ? 4'hE : 4'hF;
  // La unidad es 'U' (para V) si se selecciona, o 'A' en caso contrario.
  assign w_disp_unit_hex = (unit_select) ? 4'hB : 4'hA;

  // 4. Decodificar el valor absoluto en dígitos BCD y controlar los decodificadores de 7 segmentos.
  seg7_decoder DECODER_DIGIT_3 (  // Dígito de miles
      .clk(clk),
      .hex_digit((w_abs_data >> 4) / 1000),
      .seg7_digit(display_hex_4[6:0])
  );

  seg7_decoder DECODER_DIGIT_2 (  // Dígito de centenas
      .clk(clk),
      .hex_digit(((w_abs_data >> 4) / 100) % 10),
      .seg7_digit(display_hex_3[6:0])
  );

  seg7_decoder DECODER_DIGIT_1 (  // Dígito de decenas
      .clk(clk),
      .hex_digit(((w_abs_data >> 4) / 10) % 10),
      .seg7_digit(display_hex_2[6:0])
  );

  seg7_decoder DECODER_DIGIT_0 (  // Dígito de unidades
      .clk(clk),
      .hex_digit((w_abs_data >> 4) % 10),
      .seg7_digit(display_hex_1[6:0])
  );

  seg7_decoder DECODER_SIGN (  // Display de signo
      .clk(clk),
      .hex_digit(w_disp_sign_hex),
      .seg7_digit(display_hex_5[6:0])
  );

  seg7_decoder DECODER_UNIT (  // Display de unidad
      .clk(clk),
      .hex_digit(w_disp_unit_hex),
      .seg7_digit(display_hex_0[6:0])
  );

  // 5. Controlar los puntos decimales (DP es el bit 7, activo en bajo).
  assign display_hex_5[7] = 1'b1;  // DP del display de signo siempre apagado.
  assign display_hex_4[7] = 1'b1;  // DP del display de miles siempre apagado.
  // DP entre centenas y decenas (se activa para valores < 100).
  assign display_hex_3[7] = (w_selected_data < $signed({16'sd100, 16'sd0})) ? 1'b0 : 1'b1;
  // DP entre decenas y unidades (se activa para valores >= 100).
  assign display_hex_2[7] = (w_selected_data >= $signed({16'sd100, 16'sd0})) ? 1'b0 : 1'b1;
  assign display_hex_1[7] = 1'b1;  // DP del display de unidades siempre apagado.
  // DP del display de unidad controlado por switch.
  assign display_hex_0[7] = ~decimal_point_select;

endmodule
