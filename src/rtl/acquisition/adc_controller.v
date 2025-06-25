//======================================================================
//
// @file       adc_controller.v
// @brief      Controlador para el IP del ADC modular de Intel MAX10.
//             Encapsula la lógica de secuenciación y demultiplexación.
//
// @author     Benjamín Gubkien
// @date       2025-06-26
//
//======================================================================


//======================================================================
// @module    adc_controller
// @brief     Gestiona el IP del ADC y proporciona las lecturas de los canales.
//
// @details
// Este módulo actúa como un "wrapper" o "driver" para el IP `adc_qsys` generado
// por la herramienta Platform Designer (Qsys) de Intel. Su propósito es
// abstraer la complejidad de la interfaz de comandos y respuestas del IP.
//
// El controlador implementa dos lógicas principales:
// 1.  Secuenciador de comandos: Envía continuamente comandos al IP del ADC
//     para que realice conversiones en los canales del 1 al 5 de forma secuencial.
// 2.  Demultiplexor de respuestas: Recibe las respuestas del ADC, que llegan
//     en un único bus de datos, y las demultiplexa, almacenando el valor de cada
//     canal en su propio registro de salida (`o_adc_ch1` a `o_adc_ch5`).
//
// El resultado es una interfaz simple donde el resto del sistema puede leer
// directamente el último valor convertido de cada canal sin preocuparse por
// la gestión del ADC.
//
// @port      i_clk_50mhz      - Entrada, 1-bit,  Reloj principal del sistema (50 MHz) para el IP del ADC.
// @port      i_reset_n        - Entrada, 1-bit,  Reset síncrono activo en bajo.
// @port      o_sampling_clk   - Salida,  1-bit,  Reloj de salida del ADC, sincronizado con las respuestas.
// @port      o_adc_ch1 a o_adc_ch5 - Salida, 12-bit, Último valor crudo leído de cada canal del ADC.
//======================================================================
`timescale 1ns / 1ps

module adc_controller (
    input               i_clk_50mhz,
    input               i_reset_n,
	 output					o_sampling_clk,
    output     [11:0]   o_adc_ch1,
    output     [11:0]   o_adc_ch2,
    output     [11:0]   o_adc_ch3,
    output     [11:0]   o_adc_ch4,
    output     [11:0]   o_adc_ch5
);

    //----------- Señales de Interfaz con el IP del ADC -----------
    // --- Comandos hacia el ADC ---
    wire       w_adc_cmd_valid;
    wire [4:0] w_adc_cmd_channel;
    wire       w_adc_cmd_sop; // Start of Packet
    wire       w_adc_cmd_eop; // End of Packet
    wire       w_adc_cmd_ready;

    // --- Respuestas desde el ADC ---
    wire       w_adc_rsp_valid;
    wire [4:0] w_adc_rsp_channel;
    wire [11:0]w_adc_rsp_data;
    wire       w_adc_rsp_sop;
    wire       w_adc_rsp_eop;

    //----------- Lógica Interna del Controlador -----------
    reg [2:0] r_seq_channel = 3'b000; // Canal actual en la secuencia de solicitud

    // Registros de salida para cada canal
    reg [11:0] r_adc_ch1; /* synthesis noprune */
    reg [11:0] r_adc_ch2; /* synthesis noprune */
    reg [11:0] r_adc_ch3; /* synthesis noprune */
    reg [11:0] r_adc_ch4; /* synthesis noprune */
    reg [11:0] r_adc_ch5; /* synthesis noprune */
	 
	 wire w_sys_clk;

    //--------------------------------------------------------------------
    // Instanciación del IP Core del ADC
    //--------------------------------------------------------------------
    adc_qsys u0 (
        .clk_clk(i_clk_50mhz),
        .reset_reset_n(i_reset_n),
        .modular_adc_0_command_valid(w_adc_cmd_valid),
        .modular_adc_0_command_channel(w_adc_cmd_channel),
        .modular_adc_0_command_startofpacket(w_adc_cmd_sop),
        .modular_adc_0_command_endofpacket(w_adc_cmd_eop),
        .modular_adc_0_command_ready(w_adc_cmd_ready),
        .modular_adc_0_response_valid(w_adc_rsp_valid),
        .modular_adc_0_response_channel(w_adc_rsp_channel),
        .modular_adc_0_response_data(w_adc_rsp_data),
        .modular_adc_0_response_startofpacket(w_adc_rsp_sop),
        .modular_adc_0_response_endofpacket(w_adc_rsp_eop),
        .clock_bridge_sys_out_clk_clk(w_sys_clk)
    );

    //--------------------------------------------------------------------
    // Lógica del Secuenciador de Comandos
    //--------------------------------------------------------------------
    // Genera continuamente solicitudes de conversión para los canales 1 a 5.
    assign w_adc_cmd_sop   = 1'b1;
    assign w_adc_cmd_eop   = 1'b1;
    assign w_adc_cmd_valid = 1'b1; // Siempre estamos listos para enviar un comando
    assign w_adc_cmd_channel = r_seq_channel + 5'd1; // El IP espera canales base 1

    //--------------------------------------------------------------------
    // Lógica del Demultiplexor de Respuestas
    //--------------------------------------------------------------------
    // Captura los datos de la respuesta y los almacena en el registro del canal correspondiente.
    // También actualiza el secuenciador para solicitar el siguiente canal.
	 
   always @(posedge w_sys_clk) begin
    if (w_adc_rsp_valid) begin
      case (r_seq_channel)
        3'b000: begin
          r_adc_ch5 <= w_adc_rsp_data;
          r_seq_channel <= 3'b001;
        end  // Canal 5
        3'b001: begin
          r_adc_ch1 <= w_adc_rsp_data;
          r_seq_channel <= 3'b010;
        end  // Canal 1
        3'b010: begin
          r_adc_ch2 <= w_adc_rsp_data;
          r_seq_channel <= 3'b011;
        end  // Canal 2
        3'b011: begin
          r_adc_ch3 <= w_adc_rsp_data;
          r_seq_channel <= 3'b100;
        end  // Canal 3
        default: begin
          r_adc_ch4 <= w_adc_rsp_data;
          r_seq_channel <= 3'b000;
        end  // Canal 4
      endcase
    end
  end

    //--------------------------------------------------------------------
    // Asignación final a los puertos de salida
    //--------------------------------------------------------------------
    assign o_adc_ch1 = r_adc_ch1;
    assign o_adc_ch2 = r_adc_ch2;
    assign o_adc_ch3 = r_adc_ch3;
    assign o_adc_ch4 = r_adc_ch4;
    assign o_adc_ch5 = r_adc_ch5;
	 
	     assign o_sampling_clk = w_sys_clk;


endmodule