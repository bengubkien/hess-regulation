//======================================================================
//
// @file       telemetry_planner.v
// @brief      Traduce la selección de señales en un plan de empaquetado:
//             cuántos paquetes, qué palabras lleva cada uno y cada cuántos
//             ciclos del lazo se puede tomar una muestra.
//
// @author     bengubkien
// @date       2026-08-29
//
//======================================================================


//======================================================================
// @module    telemetry_planner
// @brief     Función combinacional pura: máscara de señales -> plan.
//
// @details
// La telemetría dejó de tener un paquete por combinación de señales. Ahora la
// interfaz manda una máscara de trece bits (registro 0x02) y la placa arma
// sola los paquetes. Este módulo es la parte que decide *cómo*: no toca datos,
// sólo la máscara.
//
// Se instancia dos veces a propósito:
//
//   - en `telemetry_sequencer`, dominio del lazo, para armar los paquetes;
//   - en `uart_rx_decoder`, dominio de clk_50, para contestar el registro
//     0x03 (el divisor) sin cruzarlo de dominio.
//
// Dos instancias de un módulo combinacional no pueden discrepar. Una función
// duplicada a mano, sí — y la discrepancia sería que el anfitrión reconstruye
// el eje temporal con un período que la placa no está usando, que es un error
// silencioso y que arruina la medición entera.
//
//----------------------------------------------------------------------
// Orden canónico
//----------------------------------------------------------------------
// El orden en el que las señales viajan por el cable. No es el orden en que la
// interfaz las muestra ni el de las columnas del CSV: está elegido para que el
// empaquetado glotón no desperdicie lugar.
//
//   índice  señal      palabras  origen
//   ------  ---------  --------  ------------------------------------------
//     0     s_1           2      superficie del convertidor 1 (SC), En20
//     1     s_2           2      superficie del convertidor 2 (LFP), En20
//     2     i_sc          1      cuenta cruda del ADC, canal 1
//     3     alpha_1       2      ganancia en uso del STC 1, En12
//     4     lambda_1      2      ganancia en uso del STC 1, En12
//     5     i_bat         1      cuenta cruda del ADC, canal 3
//     6     alpha_2       2      ganancia en uso del STC 2, En12
//     7     lambda_2      2      ganancia en uso del STC 2, En12
//     8     v_bus         1      cuenta cruda del ADC, canal 2
//     9     v_sc          1      cuenta cruda del ADC, canal 4
//    10     v_bat         1      cuenta cruda del ADC, canal 5
//    11     d_1           1      ciclo de trabajo 1, ufix12
//    12     d_2           1      ciclo de trabajo 2, ufix12
//
// Las señales de dos palabras (32 bits) y las de una (16 bits) van
// intercaladas. Con las cinco del ADC juntas adelante, el empaquetado glotón
// dejaba huecos de una palabra en tres paquetes seguidos y la selección
// completa necesitaba cinco; intercaladas entran en cuatro, que es el mínimo
// aritmético (19 palabras / 5 por paquete). Comprobado por enumeración
// exhaustiva de las 8191 selecciones posibles: ninguna pasa de cuatro
// paquetes. Ver `tb_telemetry_planner`.
//
// Un valor nunca se parte entre dos paquetes. Es lo que hace que el anfitrión
// pueda descartar una fila incompleta sin quedarse con medio número.
//
//----------------------------------------------------------------------
// Divisor de muestreo
//----------------------------------------------------------------------
// La placa fija el instante de muestreo, no la PC. El divisor sale de acá y se
// publica en el registro 0x03; el anfitrión reconstruye t[n] = n * div / 250k.
//
// El presupuesto es el del cable: 921600 baudios, 8N1, diez bits por byte, son
// unos 92600 bytes/s. Un byte tarda ~10.9 us y entre paquete y paquete se
// pierde alrededor de un ciclo del lazo mientras el empaquetador se entera de
// que el transmisor quedó libre. Así que el costo de una fila se estima como
//
//     unidades = 2*palabras + 2*paquetes + 1*paquetes
//                \_________/  \_________/  \_________/
//                   datos      cabeceras     huecos
//
// y el divisor como 31/8 = 3.875 ciclos del lazo por unidad, que es el período
// de 250 kHz dividido por el 65% del ancho de banda del cable. Ese 35% de
// margen es el que hace que la cuenta de filas perdidas del secuenciador se
// quede en cero: sin margen, el paquete de una fila todavía estaría saliendo
// cuando vence el tic de la siguiente, y el eje temporal del anfitrión — que
// supone filas consecutivas — se correría sin que nadie se entere.
//
// El piso de 16 no lo impone el cable sino la prudencia: una selección de una
// sola señal daría 20, y no hay razón para muestrear más rápido que eso.
//
// @port      sel          - Entrada, 13-bit, Máscara de señales seleccionadas.
// @port      n_words      - Salida,   5-bit, Palabras de 16 bits de una fila (0-19).
// @port      n_chunks     - Salida,   3-bit, Paquetes que ocupa una fila (0-4).
// @port      n_bytes      - Salida,   8-bit, Bytes en el cable por fila, cabeceras incluidas.
// @port      chunk_first  - Salida,  20-bit, Cuatro campos de 5 bits: primera palabra de cada paquete.
// @port      chunk_words  - Salida,  12-bit, Cuatro campos de 3 bits: palabras de cada paquete.
// @port      word_pos     - Salida,  65-bit, Trece campos de 5 bits: dónde cae cada señal en la fila.
// @port      wide         - Salida,  13-bit, Qué señales ocupan dos palabras. Constante.
// @port      div          - Salida,   8-bit, Divisor del reloj del lazo para el período de muestreo.
//======================================================================

`timescale 1ns / 1ps

module telemetry_planner (
    input      [12:0] sel        ,
    output reg [ 4:0] n_words    ,
    output reg [ 2:0] n_chunks   ,
    output reg [ 7:0] n_bytes    ,
    output reg [19:0] chunk_first,
    output reg [11:0] chunk_words,
    output reg [64:0] word_pos   ,
    output     [12:0] wide       ,
    output reg [ 7:0] div
);

  //------------------------------------------------------------------
  // Parámetros del formato
  //------------------------------------------------------------------
  // El campo de longitud del KLV es de 4 bits y el camino interno del paquete
  // es de 96 bits: doce bytes en total, dos de cabecera y diez de datos. Diez
  // bytes son cinco palabras de 16 bits.
  localparam integer MAX_CHUNK_WORDS = 5 ;
  localparam integer N_SIGNALS       = 13;

  //: Divisor mínimo. Ver el comentario de cabecera.
  localparam [7:0] DIV_FLOOR = 8'd16;

  //------------------------------------------------------------------
  // Ancho de cada señal, en palabras de 16 bits
  //------------------------------------------------------------------
  // Las de 32 bits (superficies y ganancias) ocupan dos; las cuentas del ADC y
  // los ciclos de trabajo, una. Se transmiten con su ancho nativo: convertir
  // todo a 32 bits costaría casi el doble de cable para no agregar un solo bit
  // de información.
  //
  // Se publica además como la máscara constante `wide`, para que el
  // secuenciador no tenga que repetir la tabla: una segunda copia del ancho de
  // cada señal es exactamente la clase de duplicación que después queda
  // desactualizada de un lado solo.
  //
  //                índice  12 11 10  9  8  7  6  5  4  3  2  1  0
  //                señal   d2 d1 vb vs vB l2 a2 ib l1 a1 is s2 s1
  assign wide = 13'b0_0_0_0_0_1_1_0_1_1_0_1_1;

  function [2:0] words_of;
    input integer index;
    begin
      case (index)
        0, 1      : words_of = 3'd2;  // s_1, s_2
        3, 4      : words_of = 3'd2;  // alpha_1, lambda_1
        6, 7      : words_of = 3'd2;  // alpha_2, lambda_2
        default   : words_of = 3'd1;  // ADC y ciclos de trabajo
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // Empaquetado glotón
  //------------------------------------------------------------------
  // Se recorre el orden canónico una vez. Cada señal seleccionada entra en el
  // paquete en curso si le queda lugar; si no, se cierra el paquete y se abre
  // uno nuevo. Nada se parte y nada se reordena, así que el anfitrión puede
  // repetir la misma cuenta con la misma máscara y llegar al mismo plan.
  integer i        ;
  reg [2:0] size   ;
  reg [4:0] w      ;  // palabra en curso dentro de la fila
  reg [2:0] fill   ;  // palabras ya puestas en el paquete en curso
  reg [2:0] k      ;  // paquete en curso

  always @(*) begin
    chunk_first = 20'b0;
    chunk_words = 12'b0;
    word_pos    = 65'b0;
    // Ver la nota de `p` en telemetry_sequencer: sin valor de arranque queda
    // un latch inferido sobre una variable temporal.
    size        =  3'd0;
    w           =  5'd0;
    fill        =  3'd0;
    k           =  3'd0;

    for (i = 0; i < N_SIGNALS; i = i + 1) begin
      if (sel[i]) begin
        size = words_of(i);
        if (fill + size > MAX_CHUNK_WORDS[2:0]) begin
          chunk_words[3*k+:3] = fill;
          k                   = k + 3'd1;
          fill                = 3'd0;
        end
        if (fill == 3'd0) chunk_first[5*k+:5] = w;
        word_pos[5*i+:5] = w         ;
        fill             = fill + size;
        w                = w    + size;
      end
    end

    // El último paquete se cierra fuera del lazo. Con la máscara en cero no
    // hay ninguno que cerrar, que es el caso de la telemetría detenida.
    if (fill != 3'd0) begin
      chunk_words[3*k+:3] = fill;
      k                   = k + 3'd1;
    end

    n_words  = w;
    n_chunks = k;
    // Ocho bits justos de cada lado: 2*19 + 2*4 = 46 entra de sobra, pero
    // el término izquierdo se escribía con nueve y Quartus lo truncaba.
    n_bytes  = {2'b0, w, 1'b0} + {4'b0, k, 1'b0};  // 2*palabras + 2*paquetes
  end

  //------------------------------------------------------------------
  // Divisor
  //------------------------------------------------------------------
  // unidades = 2*palabras + 3*paquetes, y div = ceil(unidades * 31 / 8).
  // El 31 es 32-1, así que la multiplicación es un desplazamiento y una resta.
  reg [15:0] units;
  reg [15:0] scaled;

  always @(*) begin
    units  = {10'b0, n_words, 1'b0} + {11'b0, n_chunks} + {10'b0, n_chunks, 1'b0};
    scaled = ((units << 5) - units + 16'd7) >> 3;
    div    = (scaled < {8'b0, DIV_FLOOR}) ? DIV_FLOOR : scaled[7:0];
  end

endmodule
