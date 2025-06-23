//======================================================================
//
// @file       klv_packer.v
// @brief      Empaqueta variables del sistema y referencias en un formato de
//             paquete KLV (Key-Length-Value) para su transmisión.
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
// Este módulo se encarga de recibir un comando desde el decodificador (`uart_rx_decoder`)
// para leer variables del sistema o referencias y codificarlas en un paquete
// de datos para su transmisión.
//
// El proceso se inicia cuando se recibe un pulso en `pack_trigger`. En ese momento,
// el módulo lee el comando de entrada (dando prioridad a `ref_command` sobre
// `data_command`) y construye el paquete KLV correspondiente en un solo ciclo de reloj.
//
// La estructura del paquete KLV personalizado es la siguiente:
// - Byte 0: Cabecera Fija (`0xFF`).
// - Byte 1: Clave (Key) y Longitud (Length).
//   - `[7:4]`: La clave, que corresponde al comando que generó el paquete.
//   - `[3:0]`: La longitud en bytes del campo de datos (Value).
//  - Bytes 2 a N: Valor. Los datos de las variables solicitadas.
//
// Una vez construido el paquete, se presenta en la salida paralela `klv_packet`,
// se indica su longitud total en `klv_packet_len`, y se genera un pulso en
// `send_trigger` para que el siguiente módulo (`klv_tx`) inicie la transmisión serie.
//
// @port      clk              - Entrada, 1-bit,  Reloj del sistema.
// @port      reset_n          - Entrada, 1-bit,  Reset síncrono activo en bajo.
// @port      data_command        - Entrada, 8-bit,  Comando principal desde el decodificador para solicitar datos.
// @port      ref_command    - Entrada, 8-bit,  Comando para solicitar el envío de una referencia. Tiene prioridad sobre `command`.
// @port      pack_trigger       - Entrada, 1-bit,  Pulso de habilitación que inicia el proceso de empaquetado.
// @port      i_sc              - Entrada, 16-bit, Dato de la corriente de los SC a empaquetar.
// @port      v_sc              - Entrada, 16-bit, Dato de la tensión de los SC a empaquetar.
// @port      i_bat             - Entrada, 16-bit, Dato de la corriente de LFP a empaquetar.
// @port      v_bus             - Entrada, 16-bit, Dato de la tensión del bus a empaquetar.
// @port      i_sc_ref          - Entrada, 32-bit, Dato de la referencia de corriente de los SC a empaquetar.
// @port      v_sc_ref          - Entrada, 32-bit, Dato de la referencia de tensión de los SC a empaquetar.
// @port      i_bat_ref         - Entrada, 32-bit, Dato de la referencia de corriente de la LFP a empaquetar.
// @port      v_bus_ref         - Entrada, 32-bit, Dato de la referencia de tensión del bus a empaquetar.
// @port      klv_packet         - Salida,  80-bit, Salida paralela del paquete KLV completo.
// @port      klv_packet_len     - Salida,  8-bit,  Longitud total en bytes del paquete KLV generado.
// @port      send_trigger - Salida,  1-bit,  Pulso para iniciar la transmisión en el módulo `klv_tx`.
//======================================================================
`timescale 1ns / 1ps

module klv_packer (
    input                 clk           ,
    input                 reset_n       ,
    input      [7     :0] data_command  ,
    input      [7     :0] ref_command   ,
    input                 pack_trigger  ,
    input      [2*8-1 :0] i_sc          ,
    input      [2*8-1 :0] v_sc          ,
    input      [2*8-1 :0] i_bat         ,
    input      [2*8-1 :0] v_bus         ,
    input      [4*8-1 :0] i_sc_ref      ,
    input      [4*8-1 :0] v_sc_ref      ,
    input      [4*8-1 :0] i_bat_ref     ,
    input      [4*8-1 :0] v_bus_ref     ,

    output     [10*8-1:0] klv_packet    ,
    output     [7     :0] klv_packet_len,
    output reg            send_trigger
);
  //------------------------------------------------------------------
  // Definición de los comandos (claves KLV)
  //------------------------------------------------------------------
  localparam IDLE            = 8'h00;  // 0: Sin operación
  localparam KLV_i_sc        = 8'h01;  // 1: Enviar i_sc
  localparam KLV_i_bat       = 8'h02;  // 2: Enviar i_bat
  localparam KLV_v_sc        = 8'h03;  // 3: Enviar v_sc
  localparam KLV_v_bus       = 8'h04;  // 4: Enviar v_bus
  localparam KLV_i_sc_v_sc   = 8'h05;  // 5: Enviar i_sc y v_sc
  localparam KLV_i_bat_v_bus = 8'h06;  // 6: Enviar i_bat y v_bus
  localparam KLV_all         = 8'h07;  // 7: Enviar todas las mediciones
  localparam KLV_i_sc_ref    = 8'h0C;  // 12: Enviar referencia de i_sc
  localparam KLV_i_bat_ref   = 8'h0D;  // 13: Enviar referencia de i_bat
  localparam KLV_v_sc_ref    = 8'h0E;  // 14: Enviar referencia de v_bus
  localparam KLV_v_bus_ref   = 8'h0F;  // 15: Enviar referencia de v_bus

  //------------------------------------------------------------------
  // Registros y señales internas
  //------------------------------------------------------------------
  reg  [ 7:0] command_case    ;  // Almacena el comando a procesar
  reg  [ 7:0] klv_packet_len_r;  // Registro interno para la longitud del paquete
  reg  [79:0] klv_packet_r    ;  // Registro interno para el paquete de datos

  // Wires intermedios para pasar las entradas a la lógica de empaquetado.
  wire [15:0] i_sc_wr ;
  wire [15:0] v_sc_wr ;
  wire [15:0] i_bat_wr;
  wire [15:0] v_bus_wr;

  assign i_sc_wr        = i_sc;
  assign v_sc_wr        = v_sc;
  assign i_bat_wr       = i_bat;
  assign v_bus_wr       = v_bus;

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
    end else begin
      send_trigger <= 1'b0;
      if (pack_trigger == 1) begin
        if (ref_command != 8'b0) begin
          command_case <= ref_command;
        end else begin
          command_case <= data_command;
        end
        case (command_case)
          IDLE: begin
            klv_packet_len_r <= 8'b0;
            send_trigger     <= 1'b0;
          end
          KLV_i_sc: begin
            klv_packet_len_r <= 8'b00000100;
            klv_packet_r     <= {
              8'b1111_1111,
              8'b0001_0010,
              i_sc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_i_bat: begin
            klv_packet_len_r <= 8'b00000100;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0010_0010,
              i_bat_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_v_sc: begin
            klv_packet_len_r <= 8'b00000100;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0011_0010,
              v_sc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_v_bus: begin
            klv_packet_len_r <= 8'b00000100;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0100_0010,
              v_bus_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_i_sc_v_sc: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0101_0100,
              i_sc_wr[2*8-1:0],
              v_sc_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_i_bat_v_bus: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0110_0100,
              i_bat_wr[2*8-1:0],
              v_bus_wr[2*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_all: begin
            klv_packet_len_r <= 8'b0000_1010;
            klv_packet_r <= {
              8'b1111_1111,
              8'b0111_1000,
              i_sc_wr[2*8-1:0],
              i_bat_wr[2*8-1:0],
              v_sc_wr[2*8-1:0],
              v_bus_wr[2*8-1:0]
            };
            send_trigger <= 1'b1;
          end
          KLV_i_sc_ref: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b1100_0100,
              i_sc_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_i_bat_ref: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b1101_0100,
              i_bat_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_v_sc_ref: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b1110_0100,
              v_sc_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          KLV_v_bus_ref: begin
            klv_packet_len_r <= 8'b00000110;
            klv_packet_r <= {
              8'b1111_1111,
              8'b1111_0100,
              v_bus_ref[4*8-1:0],
              8'b00000000,
              8'b00000000,
              8'b00000000,
              8'b00000000
            };
            send_trigger <= 1'b1;
          end
          default: command_case <= IDLE;
        endcase
      end
    end
  end
endmodule
