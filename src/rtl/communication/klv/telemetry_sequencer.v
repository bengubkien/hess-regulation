//======================================================================
//
// @file       telemetry_sequencer.v
// @brief      Congela las señales seleccionadas en un instante del lazo y las
//             va entregando al empaquetador como paquetes KLV sucesivos.
//
// @author     bengubkien
// @date       2026-08-29
//
//======================================================================


//======================================================================
// @module    telemetry_sequencer
// @brief     Muestreo por hardware y serialización de una fila de telemetría.
//
// @details
// Este módulo es el que hace que la telemetría sirva para un experimento y no
// sólo para mirar un gráfico. Dos propiedades, y las dos son suyas:
//
// 1.  **El instante de muestreo lo fija la placa.** Un contador dividido del
//     reloj del lazo de 250 kHz marca el tic; el anfitrión no pide muestras,
//     las recibe. El divisor sale de `telemetry_planner` y se publica en el
//     registro 0x03, así que la PC reconstruye t[n] = n * div / 250000 sin
//     ningún sello de tiempo en el cable.
//
//     Los sellos de tiempo del anfitrión no servían: el adaptador USB entrega
//     los bytes en lotes y retiene cada uno entre 1 y 16 ms, de modo que la
//     hora de llegada de un lote no dice nada de cuándo se midió lo que trae.
//
// 2.  **Toda la fila se congela en el mismo flanco.** En el tic se copia
//     `row_c` — la fila entera ya compactada, combinacional sobre las señales
//     vivas — a `row_q`, en una sola asignación no bloqueante. Lo que sale por
//     el cable después es esa foto, aunque tarde medio milisegundo en salir.
//     Leer cada señal en el momento de transmitirla habría mezclado instantes
//     separados por cientos de microsegundos dentro de una misma fila, que es
//     justo lo que arruina un transitorio.
//
// El único dato de las señales del ADC que no se congela acá es su propio
// muestreo: `adc_channel_*` viven en el dominio de 50 MHz y se leen sin
// sincronizador, como ya lo hacía el empaquetador. Es una exposición que
// existía antes de este módulo y no cambia con él.
//
//----------------------------------------------------------------------
// Filas perdidas
//----------------------------------------------------------------------
// Si llega un tic con la fila anterior todavía saliendo, la nueva se descarta
// y se cuenta en `drops` (registro 0x04). No se encola ni se retrasa: retrasar
// una fila correría el eje temporal del anfitrión, que supone filas
// consecutivas, y lo haría sin dejar rastro.
//
// Con el margen que deja `telemetry_planner` esto no debería ocurrir nunca. El
// contador existe para poder demostrarlo en vez de suponerlo: la interfaz lo
// lee al terminar una exportación y avisa si no es cero.
//
// @port      clk          - Entrada,  1-bit, Reloj del lazo de control (250 kHz).
// @port      reset_n      - Entrada,  1-bit, Reset síncrono activo en bajo.
// @port      enable       - Entrada,  1-bit, Telemetría en marcha (registro 0x01).
// @port      sel          - Entrada, 13-bit, Máscara de señales, ya en este dominio.
// @port      take         - Entrada,  1-bit, El empaquetador tomó el paquete ofrecido.
// @port      s_1 a d_2    - Entrada,        Las trece señales, con su ancho nativo.
// @port      chunk_packet - Salida,  96-bit, Paquete KLV completo, cabecera incluida.
// @port      chunk_len    - Salida,   8-bit, Bytes del paquete, cabecera incluida.
// @port      chunk_valid  - Salida,   1-bit, Hay un paquete esperando ser tomado.
// @port      div          - Salida,   8-bit, El divisor en uso, para el registro 0x03.
// @port      drops        - Salida,  16-bit, Filas descartadas por atraso, saturado.
//======================================================================

`timescale 1ns / 1ps

module telemetry_sequencer (
    input                clk         ,
    input                reset_n     ,
    input                enable      ,
    input      [   12:0] sel         ,
    input                take        ,

    // Las trece señales del orden canónico. Ver `telemetry_planner`.
    input signed [31:0]  s_1         ,
    input signed [31:0]  s_2         ,
    input        [15:0]  i_sc        ,
    input signed [31:0]  alpha_1     ,
    input signed [31:0]  lambda_1    ,
    input        [15:0]  i_bat       ,
    input signed [31:0]  alpha_2     ,
    input signed [31:0]  lambda_2    ,
    input        [15:0]  v_bus       ,
    input        [15:0]  v_sc        ,
    input        [15:0]  v_bat       ,
    input        [15:0]  d_1         ,
    input        [15:0]  d_2         ,

    output     [12*8-1:0] chunk_packet,
    output     [     7:0] chunk_len   ,
    output                chunk_valid ,
    output     [     7:0] div         ,
    output reg [    15:0] drops = 16'b0
);

  localparam integer N_SIGNALS  = 13 ;
  //: Palabras de 16 bits que puede llegar a tener una fila: 5 señales de una
  //: palabra más 6 de dos, en el peor caso, todas seleccionadas.
  localparam integer MAX_WORDS  = 19 ;
  //: Primera clave KLV de la telemetría. El paquete k va con la clave
  //: FIRST_KEY + k -- es decir, la clave *es* el número de pedazo -- así que
  //: la clave dice qué parte de la fila es esta y el anfitrión, que conoce la
  //: máscara, sabe qué señales hay adentro. No hace falta ningún
  //: identificador dentro del valor.
  localparam [3:0] FIRST_KEY = 4'd0;

  //------------------------------------------------------------------
  // Plan de empaquetado
  //------------------------------------------------------------------
  wire [ 4:0] n_words    ;
  wire [ 2:0] n_chunks   ;
  wire [ 7:0] n_bytes    ;
  wire [19:0] chunk_first;
  wire [11:0] chunk_words;
  wire [64:0] word_pos   ;
  wire [12:0] wide       ;

  telemetry_planner PLANNER_INST (
      .sel        (sel        ),
      .n_words    (n_words    ),
      .n_chunks   (n_chunks   ),
      .n_bytes    (n_bytes    ),
      .chunk_first(chunk_first),
      .chunk_words(chunk_words),
      .word_pos   (word_pos   ),
      .wide       (wide       ),
      .div        (div        )
  );

  //------------------------------------------------------------------
  // Las trece señales, en un bus indexable por el orden canónico
  //------------------------------------------------------------------
  // Las de 16 bits ocupan la mitad baja de su ranura y la alta se ignora. Un
  // bus plano en vez de un arreglo para que el índice variable del lazo de
  // abajo sea una selección de parte y no dependa de cómo trate cada
  // herramienta a un arreglo de wires.
  wire [N_SIGNALS*32-1:0] vals;

  assign vals = {
      {16'b0, d_2     },  // 12
      {16'b0, d_1     },  // 11
      {16'b0, v_bat   },  // 10
      {16'b0, v_sc    },  //  9
      {16'b0, v_bus   },  //  8
      lambda_2         ,  //  7
      alpha_2          ,  //  6
      {16'b0, i_bat   },  //  5
      lambda_1         ,  //  4
      alpha_1          ,  //  3
      {16'b0, i_sc    },  //  2
      s_2              ,  //  1
      s_1                 //  0
  };

  //------------------------------------------------------------------
  // La fila compactada, combinacional
  //------------------------------------------------------------------
  // Cada señal seleccionada se escribe en la posición que le dio el plan. Las
  // de 32 bits van con la palabra alta primero, que es el orden de red que usa
  // el resto del protocolo.
  //
  // Las posiciones no seleccionadas quedan en cero y nunca se transmiten: el
  // largo de cada paquete sale del plan, no de este vector.
  reg [MAX_WORDS*16-1:0] row_c;
  reg [MAX_WORDS*16-1:0] row_q = {(MAX_WORDS*16){1'b0}};

  integer i  ;
  reg [4:0] p;

  always @(*) begin
    row_c = {(MAX_WORDS*16){1'b0}};
    // Con valor de arranque: sin él `p` conserva el de la vuelta anterior en
    // las señales no seleccionadas y Quartus infiere un latch. El resultado no
    // cambia -- se escribe antes de cada lectura -- pero un latch en un bloque
    // combinacional es una advertencia que hay que poder mirar y descartar.
    p = 5'd0;
    for (i = 0; i < N_SIGNALS; i = i + 1) begin
      if (sel[i]) begin
        p = word_pos[5*i+:5];
        if (wide[i]) begin
          row_c[16*p+:16]        = vals[32*i+16+:16];
          row_c[16*(p+5'd1)+:16] = vals[32*i+:16]   ;
        end else begin
          row_c[16*p+:16] = vals[32*i+:16];
        end
      end
    end
  end

  //------------------------------------------------------------------
  // Tic de muestreo
  //------------------------------------------------------------------
  reg [7:0] div_cnt = 8'b0;
  wire      tick           ;

  assign tick = (div_cnt >= div - 8'd1);

  //------------------------------------------------------------------
  // Entrega de los paquetes de la fila
  //------------------------------------------------------------------
  reg       busy = 1'b0;
  reg [2:0] k    = 3'd0;

  // Flanco de arranque. El contador de filas perdidas se limpia acá y no
  // cuando `enable` cae, porque el anfitrión lo lee justo después de parar:
  // limpiarlo al parar hacía que leyera cero siempre, que es exactamente el
  // caso que el contador existe para delatar.
  reg  enable_q = 1'b0;
  wire enable_rise;

  assign enable_rise = enable & ~enable_q;

  // El paquete en curso es el último de la fila y el empaquetador acaba de
  // tomarlo: en este mismo ciclo el secuenciador queda libre, así que un tic
  // que caiga acá arranca una fila nueva en vez de contarse como perdida.
  wire last_taken;
  wire free_now  ;

  assign last_taken = busy & take & (k == n_chunks - 3'd1);
  assign free_now   = ~busy | last_taken                  ;

  always @(posedge clk) begin
    enable_q <= enable;

    if (!reset_n) begin
      busy    <=  1'b0;
      k       <=  3'd0;
      div_cnt <=  8'b0;
      drops   <= 16'b0;
    end else if (!enable) begin
      // Parada: se suelta la fila a medias y el divisor, pero el contador de
      // filas perdidas se conserva. Es lo que el anfitrión viene a leer.
      busy    <= 1'b0;
      k       <= 3'd0;
      div_cnt <= 8'b0;
    end else begin
      // Cada corrida empieza su cuenta de cero. En este ciclo `busy` acaba de
      // volver a cero, así que no hay ninguna pérdida que contar y la limpieza
      // no puede pisar un incremento.
      if (enable_rise) drops <= 16'b0;
      div_cnt <= tick ? 8'b0 : div_cnt + 8'd1;

      // Avance del paquete. Va antes que el tic a propósito: si los dos caen
      // en el mismo ciclo, la asignación del tic es la que queda, que es lo
      // que arranca la fila nueva sin perder un período.
      if (busy && take) begin
        if (k == n_chunks - 3'd1) busy <= 1'b0       ;
        else                      k    <= k + 3'd1   ;
      end

      if (tick) begin
        if (!free_now) begin
          // Saturado en vez de dar la vuelta: un contador que volvió a cero se
          // lee como una corrida limpia, que es la lectura equivocada.
          if (drops != 16'hFFFF) drops <= drops + 16'd1;
        end else if (n_chunks != 3'd0) begin
          row_q <= row_c;  // la foto: toda la fila, un solo flanco
          k     <= 3'd0  ;
          busy  <= 1'b1  ;
        end
      end
    end
  end

  //------------------------------------------------------------------
  // Armado del paquete KLV en curso
  //------------------------------------------------------------------
  // Cinco ranuras de 16 bits, tomadas de la fila congelada a partir de la
  // primera palabra del paquete. Las que caen más allá del largo del paquete
  // no se transmiten -- `chunk_len` las deja afuera -- pero se fuerzan a cero
  // para que no queden indefinidas en simulación.
  wire [4:0] first_word;
  wire [2:0] this_words;

  assign first_word = chunk_first[5*k+:5];
  assign this_words = chunk_words[3*k+:3];

  // La fila entra como argumento y no se lee desde adentro de la función. Es
  // deliberado: en una asignación continua la sensibilidad la dan las señales
  // que aparecen en la expresión, y una función que lee `row_q` a escondidas
  // deja la asignación sin re-evaluar cuando la foto cambia sin que cambie `k`.
  // Eso pasa en la primera fila de cada arranque, donde `k` ya vale cero — la
  // simulación entregaba el paquete anterior y la síntesis, que aplana la
  // función en lógica combinacional, no. Una discrepancia entre las dos es
  // peor que un error: hace pasar los bancos de prueba sobre hardware roto.
  function [15:0] slot;
    input [MAX_WORDS*16-1:0] row;
    input [4:0]              index;
    begin
      slot = (index < MAX_WORDS[4:0]) ? row[16*index+:16] : 16'b0;
    end
  endfunction

  assign chunk_packet = {
      8'hFF                                ,
      FIRST_KEY + {1'b0, k}, {this_words, 1'b0},  // clave y largo del valor
      slot(row_q, first_word        )       ,
      slot(row_q, first_word + 5'd1 )       ,
      slot(row_q, first_word + 5'd2 )       ,
      slot(row_q, first_word + 5'd3 )       ,
      slot(row_q, first_word + 5'd4 )
  };

  // Dos de cabecera más dos bytes por palabra.
  assign chunk_len   = {4'b0, this_words, 1'b0} + 8'd2;
  assign chunk_valid = busy                            ;

endmodule
