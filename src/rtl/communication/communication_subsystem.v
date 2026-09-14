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
// 2.  Decodificación de protocolo: Verifica las tramas de comando de nueve
//     bytes, aplica las escrituras al banco de registros del control y prepara
//     la respuesta correspondiente. Ver `uart_rx_decoder`.
// 3.  Empaquetado de datos (KLV): Arma los paquetes de telemetría y copia las
//     respuestas del banco de registros. Ver `klv_packer`.
// 4.  Gestión de transmisión: Serializa el paquete KLV y lo envía byte a byte
//     al transmisor UART.
// 5.  Transmisión física (UART): Envía los bytes serie a través del pin `uart_tx_pin`.
//
// El subsistema interactúa con el resto del diseño a través de una interfaz de
// alto nivel, exponiendo las referencias actualizadas y aceptando los datos a
// transmitir, mientras oculta la complejidad del protocolo UART/KLV.
//
// Las dos direcciones del enlace no son simétricas y no tienen por qué serlo:
//
//   PC  -> placa   trama fija de 9 bytes con sincronismo y CRC-16/MODBUS.
//                  Son comandos: uno corrompido cambia el estado de un
//                  convertidor energizado, así que se verifica antes de
//                  aplicarlo.
//
//   placa -> PC    paquetes KLV como siempre. La telemetría son miles de
//                  muestras por segundo y una corrupta es un pico en un
//                  gráfico; el chequeo de rango y el de continuidad del
//                  anfitrión alcanzan. La excepción es la clave 4, la
//                  respuesta del banco de registros, que sí lleva CRC propio
//                  porque también es información de control.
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
// @port      s_1_live, s_2_live             - Entrada, Superficies de deslizamiento, sfix32_En20.
// @port      d_1, d_2                       - Entrada, Ciclos de trabajo, ufix12.
// @port      pwm_enable        - Entrada, Llaves físicas de habilitación del PWM (SW[1:0]). Sólo se
//                                         publican en el registro de estado 0x70, para que la interfaz
//                                         pueda ver si hay etapas conmutando. No intervienen acá.
//
// @portgroup Referencias y configuración hacia el sistema
// @port      i_sc_ref a v_bus_ref 				- Salida,  Nuevas referencias de control decodificadas desde UART.
// @port      lambda_sc a alpha_bat            - Salida,  Ganancias del Super-Twisting, registros 0x20-0x23,
//                                                        en sfix32_En12. Antes eran parámetros de
//                                                        control_subsystem y cambiar una costaba compilar.
// @port      control_config                    - Salida,  Palabra de configuración del control recibida por UART (16 bits).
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

    // Variables internas del control, para la telemetría seleccionable.
    // Vienen del dominio del lazo, que es donde corre el secuenciador, así que
    // no cruzan nada.
    input signed [31:0] s_1_live,
    input signed [31:0] s_2_live,
    input        [11:0] d_1,
    input        [11:0] d_2,

    // Estado de la placa (para el registro 0x70)
    input [ 1:0] pwm_enable,

    // Salidas de referencias actualizadas
    output signed [31:0] i_sc_ref,
    output signed [31:0] i_bat_ref,
    output signed [31:0] v_sc_ref,
    output signed [31:0] v_bus_ref,

    // Ganancias que el control tiene efectivamente en uso (registros
    // 0x24-0x27). Entran desde el lazo y cruzan al dominio de clk_50
    // dentro del decodificador.
    input signed [31:0] lambda_sc_live,
    input signed [31:0] alpha_sc_live,
    input signed [31:0] lambda_bat_live,
    input signed [31:0] alpha_bat_live,

    // Ganancias del Super-Twisting recibidas por UART
    output signed [31:0] lambda_sc,
    output signed [31:0] alpha_sc,
    output signed [31:0] lambda_bat,
    output signed [31:0] alpha_bat,

    // Configuración del control recibida por UART
    output [15:0] control_config
);

  // Wires internos para interconectar los módulos
  wire wr;
  wire [7:0] wr_data;
  wire [7:0] rd_data;
  wire rxDV;
  wire init_tx;
  wire bytes_sent;
  wire        telem_run;
  wire [12:0] telem_sel;
  wire [95:0] wr_stream_klv;

  // Del secuenciador al empaquetador: un pedazo de fila por vez.
  wire [95:0] chunk_packet;
  wire [ 7:0] chunk_len;
  wire        chunk_valid;
  wire        chunk_take;
  wire [15:0] telem_drops;
  wire [7:0] klv_len;
  wire uart_tx_active;
  wire uart_tx_done;

  // Respuesta del banco de registros: el decodificador la arma entera y el
  // empaquetador la copia. Sólo el pedido y el acuse cruzan de dominio, y cada
  // uno lo hace por dos flip-flops del lado que lo recibe.
  wire [95:0] resp_packet;
  wire resp_req;
  wire resp_ack;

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
      .received_byte(rd_data),
      .resp_ack(resp_ack),
      .pwm_enable(pwm_enable),
      .telem_drops(telem_drops),
      .telem_run(telem_run),
      .telem_sel(telem_sel),
      .resp_packet(resp_packet),
      .resp_req(resp_req),
      .control_config(control_config),
      .i_sc_ref(i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref(v_sc_ref),
      .v_bus_ref(v_bus_ref),
      .lambda_sc(lambda_sc),
      .alpha_sc(alpha_sc),
      .lambda_bat(lambda_bat),
      .alpha_bat(alpha_bat),
      .lambda_sc_live(lambda_sc_live),
      .alpha_sc_live(alpha_sc_live),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live(alpha_bat_live)
  );

  // Secuenciador de telemetría: congela las señales seleccionadas en un
  // instante del lazo y las entrega de a un paquete.
  //
  // El orden de los canales del ADC lo fija acquisition_subsystem:
  // 1=i_sc, 2=v_bus, 3=i_bat, 4=v_sc, 5=v_bat (igual que en
  // processing_subsystem).
  //
  // Los canales del ADC son de 12 bits y los puertos del secuenciador de 16:
  // la extensión con ceros se hace explícita. Sin ella los cuatro bits altos
  // de cada muestra quedan sin conectar (z en simulación, atados a masa por el
  // sintetizador). Lo mismo con los ciclos de trabajo.
  telemetry_sequencer TELEMETRY_SEQ_INST (
      .clk(loop_clk),
      .reset_n(enable),
      .enable(telem_run),
      .sel(telem_sel),
      .take(chunk_take),

      .s_1({s_1_live}),
      .s_2({s_2_live}),
      .i_sc({4'b0, adc_channel_1}),
      .alpha_1(alpha_sc_live),
      .lambda_1(lambda_sc_live),
      .i_bat({4'b0, adc_channel_3}),
      .alpha_2(alpha_bat_live),
      .lambda_2(lambda_bat_live),
      .v_bus({4'b0, adc_channel_2}),
      .v_sc({4'b0, adc_channel_4}),
      .v_bat({4'b0, adc_channel_5}),
      .d_1({4'b0, d_1}),
      .d_2({4'b0, d_2}),

      .chunk_packet(chunk_packet),
      .chunk_len(chunk_len),
      .chunk_valid(chunk_valid),
      .div(),
      .drops(telem_drops)
  );

  // Empaquetador de datos en formato KLV para transmisión
  klv_packer KLV_PACKER_INST (
      .clk(loop_clk),
      .reset_n(enable),
      .telem_run(telem_run),
      .pack_trigger(bytes_sent),
      .resp_req(resp_req),
      .resp_packet(resp_packet),
      .resp_ack(resp_ack),
      .chunk_packet(chunk_packet),
      .chunk_len(chunk_len),
      .chunk_valid(chunk_valid),
      .chunk_take(chunk_take),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .send_trigger(init_tx)
  );

  // The packer publishes data and start together on loop_clk. Wait for the
  // start to cross two clk-domain FFs before klv_tx captures the packet.
  // Data remains held until bytes_sent returns low (<4 us, before the next
  // packer edge), and throughout transmission. SDC bounds this bundled data
  // path to 20 ns; earliest capture is two 50 MHz periods after publication.
  (* async_reg = "true" *) reg tx_start_meta = 0, tx_start_sync = 0;
  always @(posedge clk) begin
    if (!enable) begin
      tx_start_meta <= 0;
      tx_start_sync <= 0;
    end else begin
      tx_start_meta <= init_tx;
      tx_start_sync <= tx_start_meta;
    end
  end

  // Gestor de transmisión del paquete KLV
  klv_tx KLV_TX_INST (
      .clk(clk),
      .reset_n(enable),
      .start_packet_tx(tx_start_sync),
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
