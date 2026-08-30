//======================================================================
//
// @file       klv_packer.v
// @brief      Elige qué paquete KLV sale por la UART: la respuesta del banco
//             de registros o el próximo pedazo de una fila de telemetría.
//
// @author
// @date       2024-05-21
//
//======================================================================


//======================================================================
// @module    klv_packer
// @brief     Árbitro de paquetes KLV.
//
// @details
// Este módulo arma el paquete que sale por la UART. Se dispara con
// `pack_trigger`, que es la señal de "transmisor libre" de `klv_tx`: mientras
// haya algo que mandar, el lazo se realimenta solo y la telemetría fluye sin
// que nadie la pida byte a byte.
//
// La estructura del paquete KLV es la siguiente:
// - Byte 0: Cabecera Fija (`0xFF`).
// - Byte 1: Clave (Key) y Longitud (Length).
//   - `[7:4]`: La clave.
//   - `[3:0]`: La longitud en bytes del campo de datos (Value).
// - Bytes 2 a N: Valor.
//
// El campo de longitud es de 4 bits y el camino interno es de 96 bits, de modo
// que un paquete no puede pasar de doce bytes: dos de cabecera y diez de
// datos.
//
//----------------------------------------------------------------------
// Las claves
//----------------------------------------------------------------------
//   0-3    los pedazos de una fila de telemetría, en orden: el paquete k va
//          con la clave k. La clave *es* el número de pedazo, así que el
//          primer paquete de cada fila va con la clave 0 y el anfitrión
//          resincroniza sobre ella. Qué señales y qué anchos lleva adentro lo
//          sabe por la máscara que él mismo mandó, y por eso el valor no
//          lleva identificadores, ni número de muestra, ni sello de tiempo, ni
//          CRC: son datos crudos y nada más.
//
//          Cuatro alcanzan. Con el orden canónico de `telemetry_planner`,
//          ninguna de las 8191 selecciones posibles necesita un quinto
//          paquete.
//
//   4      la respuesta del banco de registros. Lleva CRC propio porque
//          también es información de control.
//
//   5-15   libres. Acá vivían ocho paquetes fijos, uno por combinación de
//          señales — i_sc sola, i_bat sola, el par i_sc+v_bus, "todas" — que
//          es lo que había antes de que se pudiera pedir un conjunto
//          cualquiera. Con la máscara del registro 0x02 todas esas
//          combinaciones son selecciones, así que las claves fijas eran una
//          segunda forma de decir lo mismo, con un caso de este `case` cada
//          una.
//
// Hay dos fuentes de paquetes y la respuesta tiene prioridad:
//
// 1. `resp_req` — el decodificador terminó de procesar una trama de comando y
//    dejó una respuesta lista en `resp_packet`, con su propio CRC ya
//    calculado. Este módulo no la interpreta: la copia tal cual y avisa con
//    `resp_ack`. Es un handshake de cuatro fases, así que una respuesta se
//    manda exactamente una vez aunque el disparo se repita.
//
// 2. `chunk_valid` — el secuenciador tiene un pedazo de fila esperando. Se
//    toma con `chunk_take`, un pulso de un ciclo que le dice que avance al
//    siguiente.
//
// La prioridad es la que corresponde: la telemetría se repite miles de veces
// por segundo y perder un paquete no cuesta nada, mientras que una respuesta
// ocurre una vez y el anfitrión la está esperando con un plazo.
//
// Prioridad no quiere decir que salga primero. `command_case` se lee un ciclo
// más tarde de lo que se escribe — así estaba escrito el módulo y la
// telemetría depende de ello — de modo que entre que el pedido cruza de
// dominio y que la respuesta sale caben uno o dos paquetes de telemetría.
//
// Lo que sí está garantizado es que una respuesta nunca parte un paquete de
// telemetría por la mitad: acá sólo se elige qué armar, y sólo cuando el
// transmisor ya está libre. `klv_tx` además copia el paquete y su largo a
// registros propios al arrancar, así que ni siquiera un cambio de `chunk_packet`
// a mitad de camino puede corromper lo que ya está saliendo.
//
// @port      clk            - Entrada,  1-bit, Reloj del sistema (lazo de control).
// @port      reset_n        - Entrada,  1-bit, Reset síncrono activo en bajo.
// @port      telem_run      - Entrada,  1-bit, Telemetría habilitada (registro 0x01).
// @port      pack_trigger   - Entrada,  1-bit, Transmisor libre: habilita armar un paquete.
// @port      resp_req       - Entrada,  1-bit, Hay una respuesta lista (dominio clk_50).
// @port      resp_packet    - Entrada, 96-bit, La respuesta completa, CRC incluido.
// @port      resp_ack       - Salida ,  1-bit, La respuesta fue tomada (dominio clk).
// @port      chunk_packet   - Entrada, 96-bit, El pedazo de fila ofrecido por el secuenciador.
// @port      chunk_len      - Entrada,  8-bit, Su largo total en bytes.
// @port      chunk_valid    - Entrada,  1-bit, Hay un pedazo esperando.
// @port      chunk_take     - Salida ,  1-bit, Pulso: el pedazo fue tomado.
// @port      klv_packet     - Salida,  96-bit, Salida paralela del paquete KLV completo.
// @port      klv_packet_len - Salida,   8-bit, Longitud total en bytes del paquete KLV generado.
// @port      send_trigger   - Salida,   1-bit, Pulso para iniciar la transmisión en `klv_tx`.
//======================================================================
`timescale 1ns / 1ps

module klv_packer (
    input                 clk           ,
    input                 reset_n       ,
    input                 telem_run     ,
    input                 pack_trigger  ,
    input                 resp_req      ,
    input      [12*8-1:0] resp_packet   ,
    output reg            resp_ack      ,
    input      [12*8-1:0] chunk_packet  ,
    input      [7     :0] chunk_len     ,
    input                 chunk_valid   ,
    output reg            chunk_take    ,

    output     [12*8-1:0] klv_packet    ,
    output     [7     :0] klv_packet_len,
    output reg            send_trigger
);
  //------------------------------------------------------------------
  // Selector interno
  //------------------------------------------------------------------
  // No son claves KLV ni valores de ningún registro: sólo nombran qué se está
  // por armar.
  localparam [1:0] SRC_IDLE      = 2'd0;
  localparam [1:0] SRC_TELEMETRY = 2'd1;
  localparam [1:0] SRC_RESPONSE  = 2'd2;

  //------------------------------------------------------------------
  // Registros y señales internas
  //------------------------------------------------------------------
  reg  [ 1:0] command_case = SRC_IDLE;  // Qué fuente se eligió
  reg  [ 7:0] klv_packet_len_r       ;  // Registro interno para la longitud
  reg  [95:0] klv_packet_r           ;  // Registro interno para el paquete

  //------------------------------------------------------------------
  // Pedido de respuesta, cruzado desde el dominio de clk_50
  //------------------------------------------------------------------
  // Sólo cruza el bit de pedido, por dos flip-flops. `resp_packet` no necesita
  // sincronizarse porque el decodificador lo deja quieto mientras `resp_req`
  // está en alto y no lo toca hasta ver bajar el acuse.
  reg  req_meta = 1'b0;
  reg  req_sync = 1'b0;
  wire resp_pending   ;

  always @(posedge clk) begin
    req_meta <= resp_req;
    req_sync <= req_meta;
  end

  // Una vez acusada, la respuesta deja de estar pendiente aunque el pedido
  // siga en alto. Es lo que impide que se mande dos veces mientras el
  // decodificador se entera del acuse.
  assign resp_pending = req_sync & ~resp_ack;

  //------------------------------------------------------------------
  // Asignación de salidas desde los registros internos
  //------------------------------------------------------------------

  assign klv_packet_len = klv_packet_len_r;
  assign klv_packet     = klv_packet_r    ;

  //------------------------------------------------------------------
  // Lógica principal de empaquetado KLV
  //------------------------------------------------------------------
  always @(posedge clk) begin
    if (!reset_n) begin
      command_case <= SRC_IDLE;
      send_trigger <= 1'b0    ;
      resp_ack     <= 1'b0    ;
      chunk_take   <= 1'b0    ;
    end else begin
      send_trigger <= 1'b0;
      chunk_take   <= 1'b0;

      // Cierre del handshake: el acuse se retira cuando el decodificador ya
      // retiró su pedido.
      if (!req_sync) resp_ack <= 1'b0;

      if (pack_trigger == 1) begin
        if (resp_pending)   command_case <= SRC_RESPONSE ;
        else if (telem_run) command_case <= SRC_TELEMETRY;
        else                command_case <= SRC_IDLE     ;

        case (command_case)
          SRC_IDLE: begin
            klv_packet_len_r <= 8'b0;
            send_trigger     <= 1'b0;
          end

          // El secuenciador puede no tener nada listo: entre una fila y la
          // siguiente pasan decenas de ciclos del lazo. Entonces no se arma
          // nada y se vuelve a mirar en el ciclo que viene, que es gratis
          // porque `pack_trigger` sigue en alto mientras el transmisor esté
          // libre.
          SRC_TELEMETRY: begin
            if (chunk_valid) begin
              klv_packet_len_r <= chunk_len   ;
              klv_packet_r     <= chunk_packet;
              send_trigger     <= 1'b1        ;
              chunk_take       <= 1'b1        ;
            end
          end

          // La respuesta del banco de registros viene armada de punta a punta,
          // cabecera y CRC incluidos. Acá sólo se copia y se acusa.
          //
          // Las dos líneas del final son lo que impide mandarla dos veces, y
          // hacen falta las dos. `command_case` se lee un ciclo más tarde de
          // lo que se escribe — así estaba escrito el módulo y la telemetría
          // depende de ello — de modo que esta rama se evalúa de nuevo después
          // de que la selección ya volvió a la telemetría:
          //
          //   - `resp_ack` como guarda cubre la vuelta inmediata, la del ciclo
          //     siguiente.
          //   - Devolver `command_case` a la telemetría cubre la vuelta
          //     lejana, que es la que importa: `pack_trigger` se queda en bajo
          //     mientras el paquete sale, así que `command_case` no se
          //     actualiza en todo ese rato. El acuse, en cambio, se retira en
          //     unos 12 us, cuando el decodificador ve el handshake cerrado.
          //     Al liberarse el transmisor la guarda ya no está y esta rama
          //     volvería a dispararse con la respuesta vieja.
          SRC_RESPONSE: begin
            if (!resp_ack) begin
              klv_packet_len_r <= 8'd12      ;
              klv_packet_r     <= resp_packet;
              send_trigger     <= 1'b1       ;
              resp_ack         <= 1'b1       ;
            end
            command_case <= telem_run ? SRC_TELEMETRY : SRC_IDLE;
          end

          default: command_case <= SRC_IDLE;
        endcase
      end
    end
  end
endmodule
