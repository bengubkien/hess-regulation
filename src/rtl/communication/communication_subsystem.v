//======================================================================
//
// @file       boost.v
// @brief      Módulo de nivel superior (top-level) para el firmware de los
//             convertidores elevadores (boost).
//
// @author     
// @date       
//
//======================================================================

//======================================================================
// @module    communication
// @brief     Módulo de comunicación que integra el UART y el enpaquetado KLV
//
// @details
// Este módulo implementa la lógica completa para la comunicación
// del FPGA, este se centra en:
// 1.  Comunicación: Implementa un protocolo de comunicación UART con formato
//     KLV (Key-Length-Value) para enviar datos y recibir comandos/referencias
//     desde un sistema externo (ej. Arduino, PC).
//
// @port      clk_50          - Entrada,  1-bit, Reloj principal del sistema (50 MHz). Usado para la lógica, ADC y UART.
// @port      clk             - Entrada,  1-bit, Reloj lazo de control.
// @port      serial_data_rx  - Entrada,  1-bit, La línea de entrada serie física. Debe estar en '1' en estado de reposo.
// @port      reset_n         - Entrada,  1-bit, Reset síncrono activo en bajo.
// @port      ref_load        - Entrada,  1-bit, Pulso de carga. Un flanco de subida en esta señal aplica las referencias temporales a las salidas.
// @port      i_sc            - Entrada, 16-bit, Dato de la corriente de los SC a empaquetar.
// @port      v_sc            - Entrada, 16-bit, Dato de la tensión de los SC a empaquetar.
// @port      i_bat           - Entrada, 16-bit, Dato de la corriente de LFP a empaquetar.
// @port      v_bus           - Entrada, 16-bit, Dato de la tensión del bus a empaquetar.
// @port      serial_data_tx  - Salida ,  1-bit, La línea de salida serie física. Se mantiene en '1' en estado de reposo (idle).
//
//======================================================================


module communication_subsystem(
    input                  clk_50         ,
    input                  clk            ,
    input                  serial_data_rx ,
    input  wire            reset_n        ,
    input  wire            ref_load       ,
    input       [2*8-1:0]  i_sc           ,
    input       [2*8-1:0]  v_sc           ,
    input       [2*8-1:0]  i_bat          ,
    input       [2*8-1:0]  v_bus          ,

    output wire             serial_data_tx
);

  //=======================================================
  //  Señales para comunicación (UART/KLV)
  //=======================================================
  wire                     wr           ;// Habilitación de escritura para el buffer de transmisión UART.
  wire        [       7:0] wr_data      ;// Dato a transmitir por UART.
  wire        [       7:0] rd_data      ;// Dato recibido por UART.
  wire                     rxDV         ;// Indicador de dato válido recibido por UART.
  wire                     init_tx      ;// Señal para iniciar una transmisión KLV.
  wire                     bytes_sent   ;// Indicador de que un paquete KLV ha sido enviado.
  wire        [       7:0] Rx_command   ;// Comando decodificado desde el paquete KLV recibido.
  wire        [       7:0] tx_ref       ;// Comando de referencia a enviar en paquete KLV.
  wire        [(10*8)-1:0] wr_stream_klv;// Buffer con el paquete KLV a transmitir.
  wire        [       7:0] klv_len      ;// Longitud del paquete KLV.
 
  //--------------------------------------------------------------------
  // Módulo de comunicación (UART/KLV)
  //--------------------------------------------------------------------

  // Receptor UART
  uart_rx #(
      .CLKS_PER_BIT(54)
  ) rx (
      .clk          (clk_50        ),
      .serial_data  (serial_data_rx),
      .data_valid   (rxDV          ),
      .received_byte(rd_data       )
  );

  // Decodificador de UART y gestión de referencias ---
  uart_rx_decoder RX_DECODER_INST (
      .clk          (clk       ),
      .clk_50       (clk_50    ),
      .reset_n      (reset_n   ),
      .ref_load     (ref_load  ),
      .data_valid   (rxDV      ),
      .ref_sent     (bytes_sent),
      .received_byte(rd_data   ),
      .rx_command   (Rx_command),
      .tx_ref       (tx_ref    ),
      .i_sc_ref     (I_sc_ref  ),
      .i_bat_ref    (I_bat_ref ),
      .v_sc_ref     (V_sc_ref  ),
      .v_bus_ref    (V_bus_ref)
  );

  // Empaquetador de datos en formato KLV para transmisión
  klv_packer KLV_PACK_INST (
      .clk           (clk          ),
      .reset_n       (reset_n      ),
      .data_command  (Rx_command   ),
      .ref_command   (tx_ref       ),
      .pack_trigger  (bytes_sent   ),
      .i_sc          (i_sc         ),
      .v_sc          (v_sc         ),
      .i_bat         (i_bat        ),
      .v_bus         (v_bus        ),
      .i_sc_ref      (I_sc_ref     ),
      .v_sc_ref      (V_sc_ref     ),
      .i_bat_ref     (I_bat_ref    ),
      .v_bus_ref     (V_bus_ref    ),
      .klv_packet    (wr_stream_klv),
      .klv_packet_len(klv_len      ),
      .send_trigger  (init_tx      )
  );

  // Gestor de transmisión del paquete KLV
  klv_tx KLV_TX_INST (
      .clk            (clk_50       ),
      .reset_n        (reset_n      ),
      .start_packet_tx(init_tx      ),
      .uart_tx_active (             ),
      .uart_tx_done   (             ),
      .klv_packet     (wr_stream_klv),
      .klv_packet_len (klv_len      ),
      .data_valid     (wr           ),
      .packet_tx_done (bytes_sent   ),
      .klv_tx_byte    (wr_data      )
  );

  // Transmisor UART
  uart_tx #(
      .CLKS_PER_BIT(54)
  ) tx (
      .clk         (clk_50        ),
      .data_valid  (wr            ),
      .byte_to_send(wr_data       ),
      .tx_active   (              ),
      .serial_data (serial_data_tx),
      .tx_done     (              )
  );

endmodule