//======================================================================
// @module    reset_controller
// @brief     Reset de encendido y manual, largo y en dos tramos.
//
// @details
// Lo que había acá era un detector de flanco que ponía `reset_n` en bajo
// durante UN ciclo de 50 MHz, o sea 20 ns. El dominio del lazo de control
// corre a 250 kHz, con un período de 4 us: doscientas veces más largo. Un
// pulso de 20 ns no cae sobre un flanco de ese reloj más que en un 0,5 % de
// los casos, y como los dos relojes salen del mismo PLL no es ni siquiera
// azar — que se vea o no queda fijado por el emplazamiento de cada
// compilación.
//
// El resultado era que TODA rama `if (~reset_n)` dentro de un `always @(posedge
// clk)` del dominio del lazo era código muerto. Las que se salvaban eran las
// que usan reset asíncrono (stc, adaptive_law, iir_filter, los PI), que
// atrapan el pulso por nivel. O sea que media placa arrancaba reseteada y la
// otra media no.
//
// Lo que se veía en la mesa: las ganancias del Super-Twisting arrancaban en
// cero. Su carga vive en uart_rx_decoder, en el dominio del lazo y con reset
// síncrono, así que el valor de encendido GAIN_LAMBDA_RST no llegaba nunca a
// los puertos y el único camino que quedaba era escribir una ganancia por
// UART. Hasta que alguien lo hacía, el control multiplicaba por cero y el
// convertidor no hacía nada. Lo mismo le pasaba a control_config, a telem_sel
// y a los registros de referencia.
//
// Dos resets y no uno
// -------------------
// `reset_n` no puede resetear el PLL: si se lo tiene en bajo el tiempo que
// haga falta para que el dominio lento lo vea, durante todo ese tiempo el
// dominio lento no tiene reloj con el que verlo. Es una carrera que no se
// puede ganar con una sola señal.
//
// Entonces salen dos:
//
//   `pll_reset`  corto, sólo para el PLL. Se suelta enseguida y el PLL
//                arranca a enganchar.
//   `reset_n`    se mantiene en bajo HOLD_CYCLES ciclos de 50 MHz contados
//                desde el arranque, que es mucho después de que el PLL
//                enganchó. Para cuando se suelta, el reloj del lazo lleva
//                rato corriendo y el reset se muestreó cientos de veces.
//
// El contador va en el dominio de MAX10_CLK1_50, que es la entrada del cristal
// y no depende del PLL: es el único reloj que con seguridad está corriendo
// mientras el PLL engancha.
//
// Lo que NO hace
// --------------
// La liberación no está sincronizada al reloj de cada dominio. Sale de un
// flanco de 50 MHz, así que para el dominio del lazo es asíncrona y los
// registros con reset asíncrono tienen, una vez por encendido, la ventana de
// recovery/removal clásica. Contra un reset que no funcionaba en absoluto es
// una mejora enorme, pero el paso siguiente es un sincronizador de liberación
// por dominio.
//
// @warning   Sigue sin antirrebote. Un pulsador que rebota reinicia el
//            contador varias veces, lo que alarga el reset y no lo acorta,
//            así que es inofensivo.
//
// @port      clk          - Entrada, 1-bit, MAX10_CLK1_50, directo del cristal.
// @port      manual_reset - Entrada, 1-bit, KEY[1], activo en bajo sin rebote tratado.
// @port      pll_reset    - Salida , 1-bit, Activo en ALTO, corto, sólo para clk_generator.
// @port      reset_n      - Salida , 1-bit, Activo en BAJO, largo, para todo lo demás.
//======================================================================

module reset_controller #(
    // Cuánto se mantiene el reset del sistema: 2**HOLD_BITS ciclos de 50 MHz.
    //
    // 16 bits son 65536 ciclos, 1,31 ms. El PLL de la MAX10 engancha en
    // bastante menos — decenas de microsegundos típicos, y la hoja de datos
    // acota el peor caso por debajo del milisegundo — así que para cuando esto
    // se suelta el reloj del lazo lleva rato corriendo. A 250 kHz son 327
    // ciclos del lazo con el reset puesto, contra el uno (en el mejor de los
    // casos) de antes.
    //
    // Es un parámetro y no un localparam para que un banco de pruebas pueda
    // achicarlo: comprobar el comportamiento no debería costar 1,31 ms de
    // simulación por cada reset.
    parameter integer HOLD_BITS = 16,
    // Cuánto dura el reset del PLL, en ciclos. Corto a propósito: cuanto antes
    // se suelte, antes engancha y antes arranca a contar el tiempo útil.
    parameter integer PLL_BITS  = 4
) (
    input  wire clk         ,
    input  wire manual_reset,
    output wire pll_reset   ,
    output wire reset_n
);

  localparam [HOLD_BITS:0] HOLD_CYCLES = {1'b1, {HOLD_BITS{1'b0}}};
  localparam [HOLD_BITS:0] PLL_CYCLES  = (1 << PLL_BITS);

  // Arranca en cero al configurarse la FPGA, que es lo que hace que esto sea
  // también el reset de encendido y no sólo el del pulsador.
  reg [HOLD_BITS:0] count   = {(HOLD_BITS+1){1'b0}};
  reg               key_dly = 1'b1                 ;

  // El pulsador es activo en bajo, así que el flanco que interesa es el de
  // bajada: el momento en que alguien lo aprieta. El módulo anterior
  // reaccionaba al de subida, o sea a cuando lo soltaban.
  wire key_pressed = ~manual_reset & key_dly;

  always @(posedge clk) begin
    key_dly <= manual_reset;
    if (key_pressed) count <= {(HOLD_BITS+1){1'b0}};
    // Cuenta hasta el tope y se queda ahí. Sin la saturación volvería a dar la
    // vuelta y la placa se resetearía sola cada 1,3 ms.
    else if (count != HOLD_CYCLES) count <= count + 1'b1;
  end

  assign pll_reset = (count < PLL_CYCLES);
  assign reset_n   = (count == HOLD_CYCLES);

endmodule
