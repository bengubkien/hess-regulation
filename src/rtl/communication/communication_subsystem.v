//======================================================================
//
// @file       communication_subsystem.v
// @brief      Subsistema completo de comunicación que maneja el protocolo
//             UART y el empaquetado/desempaquetado de datos KLV.
//
// @author     bengubkien
// @date       2025-06-24
//
// @copyright  Copyright (c) 2024, Tu Empresa S.A. Todos los derechos reservados.
//
// @note       Este subsistema opera en múltiples dominios de reloj y gestiona
//             la interfaz física UART, así como el protocolo de datos KLV.
//
//======================================================================


//======================================================================
// @module    communication_subsystem
// @brief     Gestiona la recepción y transmisión de datos y comandos.
//
// @details
// Este módulo encapsula toda la cadena de comunicación del sistema. Sus
// responsabilidades incluyen:
// 1.  Recepción física (UART): Recibe bytes serie a través del pin `uart_rx_pin`.
// 2.  Decodificación de protocolo: Interpreta los bytes recibidos, decodifica
//     comandos y actualiza las referencias de control (`i_sc_ref`, etc.).
// 3.  Empaquetado de datos (KLV): En respuesta a los comandos, recopila datos
//     del sistema (mediciones y referencias) y los empaqueta en formato KLV.
// 4.  Gestión de transmisión: Serializa el paquete KLV y lo envía byte a byte
//     al transmisor UART.
// 5.  Transmisión física (UART): Envía los bytes serie a través del pin `uart_tx_pin`.
//
// El subsistema interactúa con el resto del diseño a través de una interfaz de
// alto nivel, exponiendo las referencias actualizadas y aceptando los datos a
// transmitir, mientras oculta la complejidad del protocolo UART/KLV.
//
// @port      clk         		  - Entrada, Reloj principal de 50 MHz para la lógica UART.
// @port      loop_clk          - Entrada, Reloj del lazo de control para la lógica de decodificación y empaquetado.
// @port      enable      		  - Entrada, Habilitación general del subsistema de comunicación. Cableada a 1
//                                        en el nivel superior: las comunicaciones son el único camino de
//                                        configuración del control, así que apagarlas no es un modo de
//                                        operación útil. Se conserva el puerto para poder resetear el
//                                        subsistema desde un testbench.
// @port      uart_rx_pin       - Entrada, Pin físico de recepción UART (desde ARDUINO_IO[0]).
// @port      uart_tx_pin       - Salida,  Pin físico de transmisión UART (hacia ARDUINO_IO[1]).
//
// @portgroup Datos desde el sistema (para empaquetar y enviar)
// @port      adc_channel_1 a adc_channel_5  - Entrada, Datos crudos del ADC para enviar.
//
// @portgroup Referencias y configuración hacia el sistema
// @port      i_sc_ref a v_bus_ref 				- Salida,  Nuevas referencias de control decodificadas desde UART.
// @port      control_config                    - Salida,  Palabra de configuración del control recibida por UART.
//======================================================================

`timescale 1ns / 1ps

module communication_subsystem (
    // Entradas de control y reloj
    input clk,
    input loop_clk,
    input enable,

    // Interfaz física UART
    input  uart_rx_pin,
    output uart_tx_pin,

    // Datos de entrada para transmitir
    input [11:0] adc_channel_1,
    input [11:0] adc_channel_2,
    input [11:0] adc_channel_3,
    input [11:0] adc_channel_4,
    input [11:0] adc_channel_5,

    // Salidas de referencias actualizadas
    output signed [31:0] i_sc_ref,
    output signed [31:0] i_bat_ref,
    output signed [31:0] v_sc_ref,
    output signed [31:0] v_bus_ref,

    // Configuración del control recibida por UART
    output [7:0] control_config
);

  // Wires internos para interconectar los módulos
  wire wr;
  wire [7:0] wr_data;
  wire [7:0] rd_data;
  wire rxDV;
  wire init_tx;
  wire bytes_sent;
  wire [7:0] Rx_command;
  wire [7:0] tx_ref;
  wire [95:0] wr_stream_klv;
  wire [7:0] klv_len;
  wire uart_tx_active;
  wire uart_tx_done;

  //--------------------------------------------------------------------
  // Instanciación de los módulos de comunicación
  //--------------------------------------------------------------------

  // Receptor UART
  uart_rx #(
      .CLKS_PER_BIT(54)
  ) UART_RX_INST (
      .clk(clk),
      .serial_data(uart_rx_pin),
      .data_valid(rxDV),
      .received_byte(rd_data)
  );

  // Decodificador de UART y gestión de referencias
  uart_rx_decoder RX_DECODER_INST (
      .clk(loop_clk),
      .clk_50(clk),
      .reset_n(enable),
      .data_valid(rxDV),
      .ref_sent(bytes_sent),
      .received_byte(rd_data),
      .rx_command(Rx_command),
      .tx_ref(tx_ref),
      .control_config(control_config),
      .i_sc_ref(i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref(v_sc_ref),
      .v_bus_ref(v_bus_ref)
  );

  // Empaquetador de datos en formato KLV para transmisión
  klv_packer KLV_PACKER_INST (
      .clk(loop_clk),
      .reset_n(enable),
      .data_command(Rx_command),
      .ref_command(tx_ref),
      .pack_trigger(bytes_sent),
      // El orden de los canales del ADC lo fija acquisition_subsystem:
      // 1=i_sc, 2=v_bus, 3=i_bat, 4=v_sc, 5=v_bat (igual que en
      // processing_subsystem).
      // Los canales del ADC son de 12 bits y los puertos de datos del
      // empaquetador de 16: la extension con ceros se hace explicita. Sin
      // ella los cuatro bits altos de cada muestra quedan sin conectar
      // (z en simulacion, atados a masa por el sintetizador).
      .i_sc({4'b0, adc_channel_1}),
      .v_bus({4'b0, adc_channel_2}),
      .i_bat({4'b0, adc_channel_3}),
      .v_sc({4'b0, adc_channel_4}),
      .v_bat({4'b0, adc_channel_5}),
      .i_sc_ref(i_sc_ref),
      .v_sc_ref(v_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_bus_ref(v_bus_ref),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .send_trigger(init_tx)
  );

  // Gestor de transmisión del paquete KLV
  klv_tx KLV_TX_INST (
      .clk(clk),
      .reset_n(enable),
      .start_packet_tx(init_tx),
      .uart_tx_active(uart_tx_active),
      .uart_tx_done(uart_tx_done),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .data_valid(wr),
      .packet_tx_done(bytes_sent),
      .klv_tx_byte(wr_data)
  );

  // Transmisor UART
  uart_tx #(
      .CLKS_PER_BIT(54)
  ) UART_TX_INST (
      .clk(clk),
      .data_valid(wr),
      .byte_to_send(wr_data),
      .tx_active(uart_tx_active),
      .serial_data(uart_tx_pin),
      .tx_done(uart_tx_done)
  );

endmodule
