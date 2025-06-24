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
// 1.  Selección de datos: Un multiplexor interno (`data_selector_8to1`) elige
//     una de las ocho señales de datos basándose en la entrada `i_display_select`.
// 2.  Formateo de datos: La señal seleccionada pasa por un formateador
//     (`data_display_formatter`) que la escala y extrae su valor absoluto y su signo.
// 3.  Decodificación a BCD: El valor absoluto formateado se convierte a dígitos
//     BCD para su visualización.
// 4.  Decodificación a 7 segmentos: Cada dígito BCD, junto con los caracteres
//     para el signo y la unidad, se convierte a su patrón de 7 segmentos
//     correspondiente a través de decodificadores individuales.
// 5.  Control de puntos decimales: La lógica controla la posición de los
//     puntos decimales para reflejar correctamente la magnitud del valor mostrado.
//
// @port      i_clk              - Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      i_display_select   - Entrada, 3-bit,  Señal de los switches (`SW[2:0]`) para seleccionar qué dato visualizar.
// @port      i_unit_select      - Entrada, 1-bit,  Señal del switch (`SW[1]`) para seleccionar la unidad (A o V).
// @port      i_dp_select        - Entrada, 1-bit,  Señal del switch (`SW[0]`) para controlar uno de los puntos decimales.
//
// @portgroup Entradas de Datos a Visualizar
// @port      i_data_0 a i_data_7 - Entrada, 32-bit, Buses de datos con los valores del sistema a visualizar (ej. corrientes, tensiones, referencias).
//
// @portgroup Salidas a Displays
// @port      o_hex_display_0 a o_hex_display_5 - Salida, 8-bit, Buses de salida para cada uno de los 6 displays de 7 segmentos. El bit 7 controla el punto decimal.
//======================================================================
`timescale 1ns / 1ps

module display_subsystem (
    // --- Inputs ---
    input               i_clk,
    input      [2:0]    i_display_select,   // From SW[2:0]
    input               i_unit_select,      // From SW[1]
    input               i_dp_select,        // From SW[0]

    // Data inputs to be multiplexed
    input signed [31:0] data_0,           // e.g., I_sc_filt
    input signed [31:0] data_1,           // e.g., Isc_ref_input_pi
    input signed [31:0] data_2,
    input signed [31:0] data_3,
    input signed [31:0] data_4,
    input signed [31:0] data_5,
    input signed [31:0] data_6,
    input signed [31:0] data_7,

    // --- Outputs ---
    output     [7:0]    o_hex_display_0,
    output     [7:0]    o_hex_display_1,
    output     [7:0]    o_hex_display_2,
    output     [7:0]    o_hex_display_3,
    output     [7:0]    o_hex_display_4,
    output     [7:0]    o_hex_display_5
);

    // --- Internal Signals ---
    wire signed [31:0] selected_data;   // Data selected by the MUX
    wire [15:0]        data_abs;        // Absolute value of the data
    wire               data_sign; // Sign of the data
    wire [3:0]         w_disp_sign_hex;   // Hex code for the sign display
    wire [3:0]         w_disp_unit_hex;   // Hex code for the unit display

    // --- Internal Logic ---

    // 1. Multiplexor to select the variable to display
    // Note: I'm assuming you will rename your 'mux_display' module to 'data_selector_8to1'
    // and its ports as we discussed.
    mux_display MUX_DISPLAY (
        .clk(i_clk),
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

    // 2. Format the selected data (scale, abs, sign)
    // Note: Assuming you rename 'abs_sign' to 'data_display_formatter'
    abs_sign_extractor DATA_FORMATTER (
        .clk(i_clk),
        .data_signed(w_selected_data),
        .data_abs(w_abs_data),
        .data_sign(w_data_is_positive)
    );

    // 3. Generate hex codes for sign and unit displays
    // Sign is '-' if not positive, blank otherwise
    assign w_disp_sign_hex = (data_sign) ? 4'hF : 4'hE;
    // Unit is 'U' (for V) if selected, 'A' otherwise
    assign w_disp_unit_hex = (i_unit_select) ? 4'hB : 4'hA;

    // 4. Decode the absolute value into BCD digits and drive the 7-seg decoders
    // Note: Assuming you rename 'seg7_decoder' to 'seg7_decoder'
    seg7_decoder DECODER_DIGIT_3 ( // Thousands
        .clk(i_clk),
        .hex_digit((w_abs_data >> 4) / 1000),
        .seg7_digit(o_hex_display_4[6:0]) // Connect to the segments part of the output
    );

    seg7_decoder DECODER_DIGIT_2 ( // Hundreds
        .clk(i_clk),
        .hex_digit(((w_abs_data >> 4) / 100) % 10),
        .seg7_digit(o_hex_display_3[6:0])
    );

    seg7_decoder DECODER_DIGIT_1 ( // Tens
        .clk(i_clk),
        .hex_digit(((w_abs_data >> 4) / 10) % 10),
        .seg7_digit(o_hex_display_2[6:0])
    );

    seg7_decoder DECODER_DIGIT_0 ( // Ones
        .clk(i_clk),
        .hex_digit((w_abs_data >> 4) % 10),
        .seg7_digit(o_hex_display_1[6:0])
    );

    seg7_decoder DECODER_SIGN (
        .clk(i_clk),
        .hex_digit(w_disp_sign_hex),
        .seg7_digit(o_hex_display_5[6:0])
    );

    seg7_decoder DECODER_UNIT (
        .clk(i_clk),
        .hex_digit(w_disp_unit_hex),
        .seg7_digit(o_hex_display_0[6:0])
    );

    // 5. Control the decimal points (DP is bit 7, active-low)
    assign o_hex_display_5[7] = 1'b1; // Sign display DP is always off
    assign o_hex_display_4[7] = 1'b1; // Thousands display DP is always off
    // DP between hundreds and tens
    assign o_hex_display_3[7] = (w_selected_data  < $signed(
          {16'sd100, 16'sd0}
      )) ? 1'b0 : 1'b1;  
    // DP between tens and ones
    assign o_hex_display_2[7] = (w_selected_data >= $signed(
          {16'sd100, 16'sd0}
      )) ? 1'b0 : 1'b1;  
    assign o_hex_display_1[7] = 1'b1; // Ones display DP is always off
    // DP for unit display
    assign o_hex_display_0[7] = ~i_dp_select;

endmodule