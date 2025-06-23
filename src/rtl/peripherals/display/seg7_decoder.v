//======================================================================
//
// @file       seg7_decoder.v
// @brief      Decodificador de un dígito hexadecimal a patrones para un
//             display de 7 segmentos.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo tiene un comportamiento temporal inusual. La salida
//             no es combinacional; se actualiza a una frecuencia reducida
//             determinada por un contador interno.
//
//======================================================================


//======================================================================
// @module    seg7_decoder
// @brief     Convierte un dígito hexadecimal de 4 bits a su representación de 7 segmentos.
//
// @details
// Este módulo funciona como una Tabla de Búsqueda (Look-Up Table, LUT) que
// traduce un dígito de entrada de 4 bits (`hex_digit`) al patrón de 7 bits
// correspondiente para encender los segmentos de un display.
//
// La decodificación incluye los números del 0 al 9 y caracteres especiales
// para los valores hexadecimales de A a F (ej. 'A', 'U' para V, '-' para signo).
// La lógica de salida es activa en bajo, lo que significa que un '0' en un
// bit de `seg7_digit` enciende el segmento correspondiente (típico para displays de
// ánodo común).
//
// Comportamiento temporal importante:
// La salida `seg7_digit` no se actualiza inmediatamente con los cambios en `hex_digit`.
// Un contador interno hace que la decodificación se realice solo cada 125,000
// ciclos de reloj `clk`. Con un reloj de 50 MHz, esto resulta en una frecuencia
// de actualización de la salida de aproximadamente 400 Hz. Este diseño puede
// ser útil para reducir la actividad de conmutación, pero implica que la salida
// tiene una latencia significativa.
//
// @port      clk  			- Entrada, 1-bit,  Reloj del sistema que temporiza la actualización de la salida.
// @port      hex_digit 	- Entrada, 4-bit,  Dígito hexadecimal (0x0 a 0xF) a decodificar.
// @port      seg7_digit 	- Salida,  7-bit,  Patrón para los 7 segmentos del display (lógica activa en bajo).
//======================================================================

module seg7_decoder (
    clk,
    seg7_digit,
    hex_digit
);

  //--------------------------------------------------------------------
  // Puertos de entrada
  //--------------------------------------------------------------------
  input clk;
  input [3:0] hex_digit;

  //--------------------------------------------------------------------
  // Puertos de salida
  //--------------------------------------------------------------------
  output [6:0] seg7_digit;

  //--------------------------------------------------------------------
  // Registros internos
  //--------------------------------------------------------------------
  reg [ 6:0] seg7_digit;  // Registro para almacenar el patrón de salida.
  reg [17:0] contador = 0;  // Contador para reducir la frecuencia de actualización.


  //--------------------------------------------------------------------
  // Lógica del decodificador
  //--------------------------------------------------------------------
  // Este bloque actualiza la salida seg7_digit a una frecuencia reducida.
  always @(posedge clk) begin

    // La decodificación solo ocurre cuando el contador alcanza el límite.
    contador = contador + 1'b1;
    if (contador == 125000) begin
      contador = 0;

      // Tabla de Búsqueda (LUT) implementada con una sentencia case.
      case (hex_digit)
        4'h1: seg7_digit = 7'b1111001;  // ---t----
        4'h2: seg7_digit = 7'b0100100;  // |	  |
        4'h3: seg7_digit = 7'b0110000;  // lt	 rt
        4'h4: seg7_digit = 7'b0011001;  // |	  |
        4'h5: seg7_digit = 7'b0010010;  // ---m----
        4'h6: seg7_digit = 7'b0000010;  // |	  |
        4'h7: seg7_digit = 7'b1111000;  // lb	 rb
        4'h8: seg7_digit = 7'b0000000;  // |	  |
        4'h9: seg7_digit = 7'b0011000;  // ---b----
        4'ha: seg7_digit = 7'b0001000;  // A mayúscula. seg7_digit = 7'b0001000;
        4'hb: seg7_digit = 7'b1000001;  // U mayúscula. seg7_digit = 7'b0000011
        4'hc: seg7_digit = 7'b1000110;
        4'hd: seg7_digit = 7'b0100001;
        4'he: seg7_digit = 7'b1111111;  // Sin signo. seg7_digit = 7'b0000110;
        4'hf: seg7_digit = 7'b0111111;  // Signo menos. seg7_digit = 7'b0001110;
        4'h0: seg7_digit = 7'b1000000;
      endcase
    end
  end

endmodule
