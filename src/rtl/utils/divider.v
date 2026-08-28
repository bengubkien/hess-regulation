//======================================================================
//
// @file       divider.v
// @brief      División en punto fijo con signo, combinacional y saturada.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    divider
// @brief     Calcula quot = num / den en formato sfix(WIDTH, FRAC).
//
// @details
// Hace falta para el desacoplamiento, que convierte la acción del
// Super-Twisting (que vive en el espacio de la derivada de la superficie) en
// un ciclo de trabajo, dividiendo por la ganancia de entrada de la planta. Esa
// ganancia depende de v_bus y de las corrientes, así que no se puede plegar en
// una constante: hay que dividir de verdad, en cada ciclo del lazo.
//
// Es combinacional, por el mismo motivo que sqrt.v: el lazo corre a 250 kHz y
// hay 4 us de presupuesto para un camino que sintetiza en cientos de
// nanosegundos. Segmentarlo metería retardo muerto en el lazo, que es
// justamente el defecto que se acaba de sacar del controlador.
//
// Algoritmo: división con restauración, un bit de cociente por etapa. El
// dividendo se corre FRAC lugares a la izquierda antes de empezar, que es lo
// que deja el resultado en el mismo formato que los operandos.
//
// @note El módulo NO protege contra denominador cero: con den = 0 el cociente
//       satura, que es un número acotado pero sin sentido. Acotar el
//       denominador lejos de cero es responsabilidad de quien lo instancia,
//       porque sólo ahí se sabe qué valor mínimo es físicamente razonable.
//       Ver decoupling.v.
//
// @param     WIDTH - Ancho de los operandos y del resultado.
// @param     FRAC  - Bits fraccionarios. quot queda en el mismo formato.
//
// @port      num   - Entrada, WIDTH bits con signo, Numerador.
// @port      den   - Entrada, WIDTH bits con signo, Denominador.
// @port      quot  - Salida , WIDTH bits con signo, Cociente saturado.
//======================================================================

`timescale 1ns / 1ps

module divider #(
    parameter integer WIDTH = 32,
    parameter integer FRAC  = 20
) (
    input  wire signed [WIDTH-1:0] num ,
    input  wire signed [WIDTH-1:0] den ,
    output wire signed [WIDTH-1:0] quot
);

  localparam integer DW = WIDTH + FRAC;  // ancho del dividendo desplazado

  //------------------------------------------------------------------
  // Magnitudes y signo
  //------------------------------------------------------------------
  // El valor más negativo no tiene opuesto representable, así que su magnitud
  // se toma sobre un bit más y después se acota. Sin esto, -2^(WIDTH-1)
  // negado vuelve a sí mismo y el cociente sale con el signo cambiado.
  wire signed [WIDTH:0] num_ext = {num[WIDTH-1], num};
  wire signed [WIDTH:0] den_ext = {den[WIDTH-1], den};

  wire [WIDTH:0] num_mag = num[WIDTH-1] ? (~num_ext + 1'b1) : num_ext;
  wire [WIDTH:0] den_mag = den[WIDTH-1] ? (~den_ext + 1'b1) : den_ext;

  wire sign_neg = num[WIDTH-1] ^ den[WIDTH-1];

  //------------------------------------------------------------------
  // División con restauración
  //------------------------------------------------------------------
  wire [DW-1:0] dividend = {{FRAC{1'b0}}, num_mag[WIDTH-1:0]} << FRAC;

  // rem[i] es el resto antes de procesar el bit i. Se declara con un elemento
  // de más para poder escribir la etapa 0 sin caso especial.
  wire [WIDTH:0] rem  [0:DW];
  wire [DW-1:0]  qbit                ;
  wire [WIDTH:0] shifted [0:DW-1]    ;

  assign rem[DW] = {(WIDTH+1){1'b0}};

  genvar i;
  generate
    for (i = DW - 1; i >= 0; i = i - 1) begin : g_stage
      // Se baja el bit siguiente del dividendo al resto.
      assign shifted[i] = {rem[i+1][WIDTH-1:0], dividend[i]};
      assign qbit[i]    = (shifted[i] >= den_mag);
      assign rem[i]     = qbit[i] ? (shifted[i] - den_mag) : shifted[i];
    end
  endgenerate

  //------------------------------------------------------------------
  // Saturación y signo
  //------------------------------------------------------------------
  // El cociente crudo tiene DW bits y el resultado WIDTH: cuando la parte alta
  // no es cero, no entra. Saturar es preferible a truncar, que devolvería un
  // número chico justo cuando el verdadero es enorme.
  localparam [WIDTH-2:0] MAG_MAX = {(WIDTH-1){1'b1}};

  wire overflow  = |qbit[DW-1:WIDTH-1];
  wire [WIDTH-2:0] mag_raw = qbit[WIDTH-2:0];
  wire [WIDTH-2:0] mag_sat = overflow ? MAG_MAX : mag_raw;

  assign quot = sign_neg ? -{1'b0, mag_sat} : {1'b0, mag_sat};

endmodule
