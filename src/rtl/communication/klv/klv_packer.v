//======================================================================
//
// @file       klv_packer.v
// @brief      Empaqueta las mediciones del sistema y las respuestas del banco
//             de registros en formato KLV (Key-Length-Value).
//
// @author
// @date       2024-05-21
//
//======================================================================


//======================================================================
// @module    klv_packer
// @brief     Empaquetador de datos en formato KLV (Key-Length-Value).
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
//   - `[7:4]`: La clave, que corresponde al comando que generó el paquete.
//   - `[3:0]`: La longitud en bytes del campo de datos (Value).
//  - Bytes 2 a N: Valor. Los datos de las variables solicitadas.
//
// El campo de longitud es de 4 bits, de modo que el valor no puede superar los
// 15 bytes. Los dos paquetes más largos ocupan los 12 bytes completos del
// registro: el del comando 7 (todas las mediciones, cinco muestras de 16 bits)
// y el de la clave 8 (la respuesta del banco de registros).
//
// Hay dos fuentes de paquetes y la respuesta tiene prioridad:
//
// 1. `resp_req` — el decodificador terminó de procesar una trama de comando y
//    dejó una respuesta lista en `resp_packet`, con su propio CRC ya
//    calculado. Este módulo no la interpreta: la copia tal cual y avisa con
//    `resp_ack`. Es un handshake de cuatro fases, así que una respuesta se
//    manda exactamente una vez aunque el disparo se repita.
//
// 2. `data_command` — el modo de transmisión, registro 0x01 del banco. En 0 no
//    se manda telemetría.
//
// La prioridad es la que corresponde: la telemetría se repite miles de veces
// por segundo y perder un paquete no cuesta nada, mientras que una respuesta
// ocurre una vez y el anfitrión la está esperando con un plazo.
//
// Prioridad no quiere decir que salga primero. `command_case` se lee un ciclo
// más tarde de lo que se escribe — así estaba escrito el módulo y la
// telemetría depende de ello — de modo que entre que el pedido cruza de
// dominio y que la respuesta sale caben uno o dos paquetes de telemetría. La
// lectura de referencias que esto reemplazó tenía el mismo retardo. A 7.700
// paquetes por segundo son unos 130 us, y ninguna de las dos direcciones del
// enlace depende de que sea menos.
//
// Lo que sí está garantizado es que una respuesta nunca parte un paquete de
// telemetría por la mitad: acá sólo se elige qué armar, y sólo cuando el
// transmisor ya está libre.
//
// Las lecturas de referencia que antes viajaban en las claves 12 a 15
// desaparecieron: ahora son lecturas de registro (0x10 a 0x13) y se contestan
// por la clave 8, como cualquier otra. Una sola convención de direccionamiento
// en vez de dos.
//
// @port      clk            - Entrada,  1-bit, Reloj del sistema (lazo de control).
// @port      reset_n        - Entrada,  1-bit, Reset síncrono activo en bajo.
// @port      data_command   - Entrada,  8-bit, Modo de transmisión desde el decodificador.
// @port      pack_trigger   - Entrada,  1-bit, Transmisor libre: habilita armar un paquete.
// @port      resp_req       - Entrada,  1-bit, Hay una respuesta lista (dominio clk_50).
// @port      resp_packet    - Entrada, 96-bit, La respuesta completa, CRC incluido.
// @port      resp_ack       - Salida ,  1-bit, La respuesta fue tomada (dominio clk).
// @port      i_sc           - Entrada, 16-bit, Dato de la corriente de los SC a empaquetar.
// @port      v_bus          - Entrada, 16-bit, Dato de la tensión del bus a empaquetar.
// @port      i_bat          - Entrada, 16-bit, Dato de la corriente de LFP a empaquetar.
// @port      v_sc           - Entrada, 16-bit, Dato de la tensión de los SC a empaquetar.
// @port      v_bat          - Entrada, 16-bit, Dato de la tensión de la LFP a empaquetar.
// @port      klv_packet     - Salida,  96-bit, Salida paralela del paquete KLV completo.
// @port      klv_packet_len - Salida,   8-bit, Longitud total en bytes del paquete KLV generado.
// @port      send_trigger   - Salida,   1-bit, Pulso para iniciar la transmisión en `klv_tx`.
//======================================================================
`timescale 1ns / 1ps

module klv_packer (
    input                 clk           ,
    input                 reset_n       ,
    input      [7     :0] data_command  ,
    input                 pack_trigger  ,
    input                 resp_req      ,
    input      [12*8-1:0] resp_packet   ,
    output reg            resp_ack      ,
    input      [2*8-1 :0] i_sc          ,
    input      [2*8-1 :0] v_bus         ,
    input      [2*8-1 :0] i_bat         ,
    input      [2*8-1 :0] v_sc          ,
    input      [2*8-1 :0] v_bat         ,

    output     [12*8-1:0] klv_packet    ,
    output     [7     :0] klv_packet_len,
    output reg            send_trigger
);
  //------------------------------------------------------------------
  // Definición de los comandos (claves KLV)
  //------------------------------------------------------------------
  localparam IDLE           = 8'h00;  // 0: Sin operación
  localparam KLV_i_sc       = 8'h01;  // 1: Enviar i_sc
  localparam KLV_i_bat      = 8'h02;  // 2: Enviar i_bat
  localparam KLV_v_bus      = 8'h03;  // 3: Enviar v_bus
  localparam KLV_v_sc       = 8'h04;  // 4: Enviar v_sc
  localparam KLV_i_sc_v_bus = 8'h05;  // 5: Enviar i_sc y v_bus
  localparam KLV_i_bat_v_sc = 8'h06;  // 6: Enviar i_bat y v_sc
  localparam KLV_all        = 8'h07;  // 7: Enviar todas las mediciones

  // Selector interno de la respuesta del banco de registros. No es un modo de
  // transmisión: `data_command` nunca puede valer 8, porque el registro 0x01
  // rechaza cualquier valor mayor que 7.
  localparam KLV_response   = 8'h08;

  //------------------------------------------------------------------
  // Registros y señales internas
  //------------------------------------------------------------------
  reg  [ 7:0] command_case = IDLE;  // Almacena el comando a procesar
  reg  [ 7:0] klv_packet_len_r  ;  // Registro interno para la longitud del paquete
  // El paquete más largo es el de KLV_all y el de la respuesta: cabecera +
  // clave/longitud + diez bytes de datos = 12 bytes. Los paquetes más cortos
  // se rellenan con ceros hasta completar este ancho; el relleno se escribe
  // como un literal dimensionado (p. ej. 64'd0) en vez de una lista de bytes
  // sueltos, para que el ancho de cada concatenación sea evidente y no dependa
  // de contar líneas.
  reg  [95:0] klv_packet_r      ;  // Registro interno para el paquete de datos

  // Wires intermedios para pasar las entradas a la lógica de empaquetado.
  wire [15:0] i_sc_wr ;
  wire [15:0] v_bus_wr;
  wire [15:0] i_bat_wr;
  wire [15:0] v_sc_wr ;
  wire [15:0] v_bat_wr;

  assign i_sc_wr  = i_sc ;
  assign v_bus_wr = v_bus;
  assign i_bat_wr = i_bat;
  assign v_sc_wr  = v_sc ;
  assign v_bat_wr = v_bat;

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
  // Este bloque síncrono se activa con `pack_trigger` y construye el paquete
  // KLV en un solo ciclo de reloj basado en el comando de entrada.

  always @(posedge clk) begin
    if (!reset_n) begin
      command_case <= IDLE;
      send_trigger <= 1'b0;
      resp_ack     <= 1'b0;
    end else begin
      send_trigger <= 1'b0;

      // Cierre del handshake: el acuse se retira cuando el decodificador ya
      // retiró su pedido.
      if (!req_sync) resp_ack <= 1'b0;

      if (pack_trigger == 1) begin
        if (resp_pending) begin
          command_case <= KLV_response;
        end else begin
          command_case <= data_command;
        end
        case (command_case)
          IDLE: begin
            klv_packet_len_r <= 8'b0;
            send_trigger     <= 1'b0;
          end
          KLV_i_sc: begin
            klv_packet_len_r <= 8'd4;
            klv_packet_r     <= {8'b1111_1111, 8'b0001_0010, i_sc_wr, 64'd0};
            send_trigger     <= 1'b1;
          end
          KLV_i_bat: begin
            klv_packet_len_r <= 8'd4;
            klv_packet_r     <= {8'b1111_1111, 8'b0010_0010, i_bat_wr, 64'd0};
            send_trigger     <= 1'b1;
          end
          KLV_v_bus: begin
            klv_packet_len_r <= 8'd4;
            klv_packet_r     <= {8'b1111_1111, 8'b0011_0010, v_bus_wr, 64'd0};
            send_trigger     <= 1'b1;
          end
          KLV_v_sc: begin
            klv_packet_len_r <= 8'd4;
            klv_packet_r     <= {8'b1111_1111, 8'b0100_0010, v_sc_wr, 64'd0};
            send_trigger     <= 1'b1;
          end
          KLV_i_sc_v_bus: begin
            klv_packet_len_r <= 8'd6;
            klv_packet_r     <= {8'b1111_1111, 8'b0101_0100, i_sc_wr, v_bus_wr, 48'd0};
            send_trigger     <= 1'b1;
          end
          KLV_i_bat_v_sc: begin
            klv_packet_len_r <= 8'd6;
            klv_packet_r     <= {8'b1111_1111, 8'b0110_0100, i_bat_wr, v_sc_wr, 48'd0};
            send_trigger     <= 1'b1;
          end
          // Cinco muestras de 16 bits, sin relleno. v_bat va al final, de modo
          // que los ocho primeros bytes de datos son idénticos a los que
          // enviaba la versión de cuatro señales.
          KLV_all: begin
            klv_packet_len_r <= 8'd12;
            klv_packet_r     <= {8'b1111_1111, 8'b0111_1010,
                                 i_sc_wr, i_bat_wr, v_bus_wr, v_sc_wr, v_bat_wr};
            send_trigger     <= 1'b1;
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
          //   - Devolver `command_case` a `data_command` cubre la vuelta
          //     lejana, que es la que importa: `pack_trigger` se queda en bajo
          //     los ~130 us que tarda el paquete en salir, así que
          //     `command_case` no se actualiza en todo ese rato. El acuse, en
          //     cambio, se retira en unos 12 us, cuando el decodificador ve el
          //     handshake cerrado. Al liberarse el transmisor la guarda ya no
          //     está y esta rama volvería a dispararse con la respuesta vieja.
          KLV_response: begin
            if (!resp_ack) begin
              klv_packet_len_r <= 8'd12      ;
              klv_packet_r     <= resp_packet;
              send_trigger     <= 1'b1       ;
              resp_ack         <= 1'b1       ;
            end
            command_case <= data_command;
          end
          default: command_case <= IDLE;
        endcase
      end
    end
  end
endmodule
