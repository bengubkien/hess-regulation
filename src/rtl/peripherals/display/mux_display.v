//======================================================================
//
// @file       mux_display.v
// @brief      Implementa un multiplexor síncrono de 8 a 1 para buses de datos
//             de 32 bits.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo es síncrono, lo que significa que la salida se
//             actualiza un ciclo de reloj después de que cambie la señal
//             de selección.
//
//======================================================================


//======================================================================
// @module    mux_display
// @brief     Multiplexor síncrono de 8 a 1 para buses de 32 bits.
//
// @details
// Este módulo selecciona una de sus ocho entradas de datos de 32 bits (`data_1`
// a `data_8`) y la dirige a su única salida (`data_selected`). La selección se controla
// mediante la señal de entrada de 3 bits `select`.
//
// El módulo es síncrono. La selección se realiza dentro de un bloque
// `always` sensible al flanco de subida del reloj. Esto implica que si la
// señal de selección `select` cambia, la salida `data_selected` reflejará el nuevo dato
// seleccionado en el siguiente ciclo de reloj. Este comportamiento registrado
// ayuda a prevenir glitches en la salida que podrían ocurrir en un multiplexor
// puramente combinacional si las señales de selección no son estables.
//
// Tabla de Selección:
// - select = 3'b000 -> data_selected = data_1
// - select = 3'b001 -> data_selected = data_2
// - ...
// - select = 3'b111 -> data_selected = data_8
//
// @port      clk 				 - Entrada, 1-bit,  Reloj del sistema para la lógica síncrona.
// @port      select  			 - Entrada, 3-bit,  Señal de selección que determina cuál entrada se dirige a la salida.
// @port      data_1 			 - Entrada, 32-bit, Entrada de datos 1.
// @port      data_2 			 - Entrada, 32-bit, Entrada de datos 2.
// @port      data_3 			 - Entrada, 32-bit, Entrada de datos 3.
// @port      data_4 			 - Entrada, 32-bit, Entrada de datos 4.
// @port      data_5 			 - Entrada, 32-bit, Entrada de datos 5.
// @port      data_6 			 - Entrada, 32-bit, Entrada de datos 6.
// @port      data_7 			 - Entrada, 32-bit, Entrada de datos 7.
// @port      data_8 			 - Entrada, 32-bit, Entrada de datos 8.
// @port      data_selected	 - Salida,  32-bit, Salida de datos seleccionada.
//======================================================================

`timescale 1ns / 1ps

module mux_display (
    clk,
    select,
    data_1,
    data_2,
    data_3,
    data_4,
    data_5,
    data_6,
    data_7,
    data_8,
    data_selected
);

  // Puertos de entrada
  input clk;
  input [2:0] select;
  input [31:0] data_1;
  input [31:0] data_2;
  input [31:0] data_3;
  input [31:0] data_4;
  input [31:0] data_5;
  input [31:0] data_6;
  input [31:0] data_7;
  input [31:0] data_8;

  // Puertos de salida
  output signed [31:0] data_selected;


  // Registros internos
  reg signed [31:0] in_selected;  // Registro para almacenar la salida seleccionada.

  // Lógica del multiplexor síncrono
  // En cada flanco de reloj, se selecciona una de las entradas basándose
  // en el valor de 'select' y se almacena en el registro 'in_selected'.
  always @(posedge clk) begin
    case (select)
      3'b000: in_selected <= data_1;
      3'b001: in_selected <= data_2;
      3'b010: in_selected <= data_3;
      3'b011: in_selected <= data_4;
      3'b100: in_selected <= data_5;
      3'b101: in_selected <= data_6;
      3'b110: in_selected <= data_7;
      3'b111: in_selected <= data_8;
    endcase
  end

  // Asigna el valor registrado a la salida.
  assign data_selected = in_selected;

endmodule
