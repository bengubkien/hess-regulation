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
// 1.  Recepción física (UART): Recibe bytes serie a través del pin `i_uart_rx_pin`.
// 2.  Decodificación de protocolo: Interpreta los bytes recibidos, decodifica
//     comandos y actualiza las referencias de control (`o_isc_ref`, etc.).
// 3.  Empaquetado de datos (KLV): En respuesta a los comandos, recopila datos
//     del sistema (mediciones y referencias) y los empaqueta en formato KLV.
// 4.  Gestión de transmisión: Serializa el paquete KLV y lo envía byte a byte
//     al transmisor UART.
// 5.  Transmisión física (UART): Envía los bytes serie a través del pin `o_uart_tx_pin`.
//
// El subsistema interactúa con el resto del diseño a través de una interfaz de
// alto nivel, exponiendo las referencias actualizadas y aceptando los datos a
// transmitir, mientras oculta la complejidad del protocolo UART/KLV.
//
// @port      i_clk_50mhz         - Entrada, Reloj principal de 50 MHz para la lógica UART.
// @port      i_loop_clk          - Entrada, Reloj del lazo de control para la lógica de decodificación y empaquetado.
// @port      i_comms_enable      - Entrada, Habilitación general del subsistema de comunicación (desde SW[8]).
// @port      i_ref_load_trigger  - Entrada, Pulso para cargar las nuevas referencias recibidas (desde KEY[0]).
// @port      i_uart_rx_pin       - Entrada, Pin físico de recepción UART (desde ARDUINO_IO[0]).
// @port      o_uart_tx_pin       - Salida,  Pin físico de transmisión UART (hacia ARDUINO_IO[1]).
//
// @portgroup Datos desde el sistema (para empaquetar y enviar)
// @port      i_adc_ch1 a i_adc_ch4 - Entrada, Datos crudos del ADC para enviar.
// @port      i_isc_ref a i_vbus_ref - Entrada, Referencias actuales del sistema para enviar.
//
// @portgroup Referencias hacia el sistema (actualizadas por comunicación)
// @port      o_isc_ref a o_vbus_ref - Salida,  Nuevas referencias de control decodificadas desde UART.
//======================================================================

`timescale 1ns / 1ps

module communication_subsystem (
    // --- Entradas de Control y Reloj ---
    input               i_clk_50mhz,
    input               i_loop_clk,
    input               i_comms_enable,
    input               i_ref_load_trigger,

    // --- Interfaz Física UART ---
    input               i_uart_rx_pin,
    output              o_uart_tx_pin,

    // --- Datos de entrada para transmitir ---
    input      [11:0]   i_adc_ch1,
    input      [11:0]   i_adc_ch2,
    input      [11:0]   i_adc_ch3,
    input      [11:0]   i_adc_ch4,
    input signed [31:0] i_isc_ref_in,
    input signed [31:0] i_vsc_ref_in,
    input signed [31:0] i_ibat_ref_in,
    input signed [31:0] i_vbus_ref_in,

    // --- Salidas de Referencias actualizadas ---
    output signed [31:0] o_isc_ref,
    output signed [31:0] o_ibat_ref,
    output signed [31:0] o_vsc_ref,
    output signed [31:0] o_vbus_ref
);

    //----------- Wires Internos para interconectar los módulos -----------
    wire wr;
    wire [7:0] wr_data;
    wire [7:0] rd_data;
    wire rxDV;
    wire init_tx;
    wire bytes_sent;
    wire [7:0] Rx_command;
    wire [7:0] tx_ref;
    wire [79:0] wr_stream_klv;
    wire [7:0] klv_len;

    //--------------------------------------------------------------------
    // Instanciación de los módulos de comunicación
    //--------------------------------------------------------------------

    // Receptor UART
    uart_rx #(
        .CLKS_PER_BIT(54)
    ) rx (
        .clk(i_clk_50mhz),
        .serial_data(i_uart_rx_pin),
        .data_valid(rxDV),
        .received_byte(rd_data)
    );

    // Decodificador de UART y gestión de referencias
    uart_rx_decoder RX_DECODER_INST (
        .clk(i_loop_clk),
        .clk_50(i_clk_50mhz),
        .reset_n(i_comms_enable),
        .ref_load(i_ref_load_trigger),
        .data_valid(rxDV),
        .ref_sent(bytes_sent),
        .received_byte(rd_data),
        .rx_command(Rx_command),
        .tx_ref(tx_ref),
        .i_sc_ref(o_isc_ref),
        .i_bat_ref(o_ibat_ref),
        .v_sc_ref(o_vsc_ref),
        .v_bus_ref(o_vbus_ref)
    );

    // Empaquetador de datos en formato KLV para transmisión
    klv_packer KLV_PACKER_INST (
        .clk(i_loop_clk),
        .reset_n(i_comms_enable),
        .data_command(Rx_command),
        .ref_command(tx_ref),
        .pack_trigger(bytes_sent),
        .i_sc(i_adc_ch1),
        .v_sc(i_adc_ch2),
        .i_bat(i_adc_ch3),
        .v_bus(i_adc_ch4),
        .i_sc_ref(i_isc_ref_in),
        .v_sc_ref(i_vsc_ref_in),
        .i_bat_ref(i_ibat_ref_in),
        .v_bus_ref(i_vbus_ref_in),
        .klv_packet(wr_stream_klv),
        .klv_packet_len(klv_len),
        .send_trigger(init_tx)
    );

    // Gestor de transmisión del paquete KLV
    klv_tx KLV_TX_INST (
        .clk(i_clk_50mhz),
        .reset_n(i_comms_enable),
        .start_packet_tx(init_tx),
        .uart_tx_active(),
        .uart_tx_done(),
        .klv_packet(wr_stream_klv),
        .klv_packet_len(klv_len),
        .data_valid(wr),
        .packet_tx_done(bytes_sent),
        .klv_tx_byte(wr_data)
    );

    // Transmisor UART
    uart_tx #(
        .CLKS_PER_BIT(54)
    ) tx (
        .clk(i_clk_50mhz),
        .data_valid(wr),
        .byte_to_send(wr_data),
        .tx_active(),
        .serial_data(o_uart_tx_pin),
        .tx_done()
    );

endmodule