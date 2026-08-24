//======================================================================
//
// @file       klv_tx.v
// @brief      Gestiona la transmisión serie de un paquete KLV, enviándolo
//             byte a byte a un módulo UART TX.
//
// @author     
// @date     
//
//======================================================================

//======================================================================
// @module    klv_tx
// @brief     Serializador de paquetes KLV para un transmisor UART.
//
// @details
// Ya que el módulo de transmisión UART (`uart_tx`) solo puede enviar la
// información de a un byte, es necesario este módulo para que reciba un
// paquete KLV completo y lo envíe byte a byte al transmisor.
//
// El proceso se inicia con un pulso en `start_packet_tx`. En ese momento, el módulo
// captura el paquete de datos (`klv_packet`) y su longitud (`klv_packet_len`).
// Una máquina de estados interna se encarga de:
// 1.  Presentar el primer byte del paquete en `klv_tx_byte`.
// 2.  Generar un pulso en `data_valid` para que el `uart_tx` inicie la transmisión.
// 3.  Esperar a que el `uart_tx` indique que ha terminado (con la señal `uart_tx_done`).
// 4.  Incrementar el índice y presentar el siguiente byte.
// 5.  Repetir el proceso hasta que se hayan enviado todos los bytes del paquete.
//
// La señal `packet_tx_done` se mantiene en bajo durante la transmisión y vuelve
// a alto cuando el paquete completo ha sido enviado, sirviendo como señal de
// "listo" para el módulo `klv_packer`.
//
// @port      clk           	- Entrada,  1-bit, Reloj del sistema.
// @port      reset_n       	- Entrada,  1-bit, Reset síncrono activo en bajo.
// @port      start_packet_tx - Entrada,  1-bit, "Initiate Transmit". Un pulso inicia la transmisión de un nuevo paquete.
// @port      uart_tx_active  - Entrada,  1-bit, Señal desde `uart_tx` que indica que está ocupado.
// @port      uart_tx_done    - Entrada,  1-bit, Pulso desde `uart_tx` que indica que ha terminado de enviar un byte.
// @port      klv_packet     	- Entrada, 80-bit, El paquete KLV completo a transmitir.
// @port      klv_packet_len 	- Entrada,  8-bit, La longitud en bytes del paquete actual.
// @port      data_valid      - Salida ,  1-bit, "data_validite". Pulso de habilitación para el `uart_tx` (equivalente a su `i_Tx_DV`).
// @port      packet_tx_done  - Salida ,  1-bit, Indica que todos los bytes del paquete han sido enviados. Se mantiene en '1' en estado de reposo.
// @port      klv_tx_byte 		- Salida ,  8-bit, El byte actual del paquete que se está enviando al `uart_tx`.
//======================================================================

`timescale 1ns / 1ps

module klv_tx (
    input                 clk            ,
    input                 reset_n        ,
    input                 start_packet_tx,
    input                 uart_tx_active ,
    input                 uart_tx_done   ,
    input      [12*8-1:0] klv_packet     ,
    input      [     7:0] klv_packet_len ,
    output reg            data_valid     ,
    output reg            packet_tx_done ,
    output     [     7:0] klv_tx_byte
);

  //------------------------------------------------------------------
  // Definición de los estados de la máquina de estados
  //------------------------------------------------------------------
  localparam IDLE    = 2'b00;  // Estado de reposo, esperando un nuevo paquete.
  localparam TX_BYTE = 2'b01;  // Presenta el siguiente byte en la salida.
  localparam TX_WAIT = 2'b10;  // Espera a que el UART termine de enviar el byte actual.


  //------------------------------------------------------------------
  // Registros y señales internas
  //------------------------------------------------------------------
  reg  [ 4:0] byte_index       = 0   ;  // Índice del byte actual a transmitir.
  reg  [ 2:0] state            = IDLE;  // Estado actual de la FSM.
  reg  [95:0] klv_packet_r           ;  // Registro para almacenar el paquete a transmitir.
  reg  [ 7:0] klv_packet_len_r       ;  // Registro para almacenar la longitud del paquete.
  reg  [ 7:0] klv_tx_byte_r          ;  // Registro para el byte de salida.

  // Wires intermedios
  wire [95:0] klv_packet_data_valid;
  wire [ 7:0] klv_packet_len_data_valid;
  
  assign klv_packet_data_valid     = klv_packet    ;
  assign klv_packet_len_data_valid = klv_packet_len;

  // Asignación de la salida desde el registro interno.
  assign klv_tx_byte               = klv_tx_byte_r ;


  //------------------------------------------------------------------
  // Máquina de estados principal que gestiona la transmisión byte a byte
  //------------------------------------------------------------------
  always @(posedge clk) begin
    if (!reset_n) begin
      state <= IDLE;
      klv_tx_byte_r <= 8'b0;
    end else begin
      case (state)
        IDLE: begin
          data_valid <= 1'b0    ;
          byte_index <= 0       ;
          packet_tx_done <= 1'b1;
          if (start_packet_tx) begin
            //data_valid = 1'b1;
            //byte_index = 0;
            klv_packet_r     <= klv_packet_data_valid    ;//{8'b0100_0100,in1[3:0],in0[3:0],milis[7:0],6'b010100,milis[9:8]};
            klv_packet_len_r <= klv_packet_len_data_valid;
            packet_tx_done   <= 1'b0                     ;
            state            <= TX_BYTE                  ;
          end
        end

        TX_BYTE: begin
          //data_valid = 1'b1;
          klv_tx_byte_r <= klv_packet_r[12*8-1-8*byte_index-:8];
          state         <= TX_WAIT                             ;
        end

        TX_WAIT: begin
          if (uart_tx_active || uart_tx_done) data_valid <= 1'b0;
          else data_valid                                <= 1'b1;

          if (uart_tx_done) begin
            if (byte_index == klv_packet_len_r - 1) begin
              packet_tx_done <= 1'b1;
              klv_tx_byte_r  <= 8'b0;
              state          <= IDLE;
            end else begin
              byte_index <= byte_index + 5'd1;
              state      <= TX_BYTE          ;
            end
          end else begin
            state <= TX_WAIT;
          end
        end

        default: state <= IDLE;
      endcase
    end
  end
endmodule
