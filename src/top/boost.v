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
// @module    boost
// @brief     Módulo principal que integra el sistema de control, comunicación y
//            periféricos para convertidores elevadores.
//
// @details
// Este módulo implementa la lógica completa para el control de un convertidor
// de potencia. La arquitectura se centra en:
//
// 1.  Adquisición de datos: Utiliza un ADC (instanciado desde Qsys) para
//     muestrear secuencialmente las tensiones y corrientes del sistema,
//     incluyendo las de los supercapacitores (SC) y baterías (BAT).
//
// 2.  Sistema de control: Implementa lazos de control para ambos convertidores.
//
// 3.  Generación de PWM: Genera las señales PWM complementarias (D y 1-D)
//     para controlar ambos convertidores.
//
// 4.  Interfaz de usuario: Interactúa con el usuario a través de:
//     - Switches (SW) para configurar modos de operación y habilitaciones.
//     - Pulsadores (KEY) para reset y cambio de referencias.
//     - LEDs (LEDR) para indicación de estado.
//     - Displays de 7 segmentos (HEX) para visualizar mediciones y referencias.
//
// 5.  Comunicación: Implementa un protocolo de comunicación UART con formato
//     KLV (Key-Length-Value) para enviar datos y recibir comandos/referencias
//     desde un sistema externo (ej. Arduino, PC).
//
// @port      ADC_CLK_10      - Input,  1-bit,  Reloj de entrada para el ADC (no utilizado actualmente).
// @port      MAX10_CLK1_50   - Input,  1-bit,  Reloj principal del sistema (50 MHz). Usado para la lógica, ADC y UART.
// @port      MAX10_CLK2_50   - Input,  1-bit,  Reloj secundario de 50 MHz (no utilizado).
//
// @portgroup Pantallas de 7 segmentos
// @port      HEX0            - Output, 8-bit,  Salida para el display de 7 segmentos 0.
// @port      HEX1            - Output, 8-bit,  Salida para el display de 7 segmentos 1.
// @port      HEX2            - Output, 8-bit,  Salida para el display de 7 segmentos 2.
// @port      HEX3            - Output, 8-bit,  Salida para el display de 7 segmentos 3.
// @port      HEX4            - Output, 8-bit,  Salida para el display de 7 segmentos 4.
// @port      HEX5            - Output, 8-bit,  Salida para el display de 7 segmentos 5.
//
// @portgroup Pulsadores
// @port      KEY             - Input,  2-bit,  Pulsadores de la placa.
//                                              - KEY[0]: Carga de nuevas referencias recibidas por UART.
//                                              - KEY[1]: Reset manual del sistema (activo en bajo).
//
// @portgroup LEDs de estado
// @port      LEDR            - Output, 10-bit, LEDs indicadores.
//                                              - LEDR[9]: Togglea con el reloj del lazo de control (loop_clk), para depuración.
//                                              - LEDR[8]: No utilizado.
//                                              - LEDR[7]: Indica si el PWM del convertidor 2 está activo.
//                                              - LEDR[6]: Indica si el PWM del convertidor 1 está activo.
//                                              - LEDR[5:0]: No utilizados.
//
// @portgroup Switches de configuración
// @port      SW              - Input,  10-bit, Switches para configuración estática del sistema.
//                                              - SW[0]: Selección de visualización (0: medición, 1: referencia).
//                                              - SW[1]: Selección de variable (0: corriente, 1: tensión).
//                                              - SW[2]: Selección de convertidor (0: convertidor 1, 1: convertidor 2).
//                                              - SW[3]: Habilitación del PI de tensión del bus (0: deshabilitado, 1: habilitado).
//                                              - SW[4]: Habilitación de regulación de tensión de los SC (0: ref. automática, 1: ref. manual).
//                                              - SW[5]: Habilitación de la prealimentación (feedforward) (0: deshabilitado, 1: habilitado).
//                                              - SW[6]: Habilitación de la salida PWM 1 (0: deshabilitado, 1: habilitado).
//                                              - SW[7]: Habilitación de la salida PWM 2 (0: deshabilitado, 1: habilitado).
//                                              - SW[8]: Habilitación del módulo de comunicación (0: deshabilitado, 1: habilitado).
//                                              - SW[9]: Habilitación de gain-scheduling (GS) en el PI de tensión (0: fija, 1: habilitada).
//
// @portgroup Interfaz externa (Arduino)
// @port      ARDUINO_IO      - Inout,  16-bit, Pines de propósito general conectados a un header tipo Arduino.
//                                              - ARDUINO_IO[13]: Salida PWM1B (1-D1), llave superior del convertidor 1.
//                                              - ARDUINO_IO[12]: Salida PWM1A (D1), llave inferior del convertidor 1.
//                                              - ARDUINO_IO[11]: Salida PWM2B (1-D2), llave superior del convertidor 2.
//                                              - ARDUINO_IO[10]: Salida PWM2A (D2), llave inferior del convertidor 2.
//                                              - ARDUINO_IO[1]:  Salida UART TX.
//                                              - ARDUINO_IO[0]:  Entrada UART RX.
// @port      ARDUINO_RESET_N - Inout,  1-bit,  Reset del dispositivo conectado al header Arduino (no utilizado por este módulo).
//======================================================================

module boost (

    // Entradas de reloj
    input ADC_CLK_10,
    input MAX10_CLK1_50,
    input MAX10_CLK2_50,

    // Salida a display 7 segmentos
    output [7:0] HEX0,
    output [7:0] HEX1,
    output [7:0] HEX2,
    output [7:0] HEX3,
    output [7:0] HEX4,
    output [7:0] HEX5,

    // Entradas de pulsadores
    input [1:0] KEY,

    // Salidas a LEDs
    output [9:0] LEDR,

    // Entradas de switches
    input [9:0] SW,

    // Arduino
    inout [15:0] ARDUINO_IO,
    inout        ARDUINO_RESET_N
);

  //=======================================================
  //  Declaraciones de señales internas (WIRE/REG)
  //=======================================================

  // Señales de reloj y reset
  wire pwm_clk;  // Reloj para contadores PWM.
  wire loop_clk;  // Reloj del lazo de control.
  wire sys_clk;  // Reloj de salida del ADC.
  wire reset_n;  // Reset del ADC.

  // Señales PWM
  wire pwm1A, pwm1B;  // Salidas PWM complementarias (D y 1-D) para el convertidor 1.
  wire pwm2A, pwm2B;  // Salidas PWM complementarias (D y 1-D) para el convertidor 2.

  // Señales medidas y filtradas
  wire signed [      31:0] I_sc;  // Corriente medida del supercapacitor.
  wire signed [      31:0] I_sc_filt;  // Corriente filtrada del supercapacitor.
  wire signed [      31:0] I_bat;  // Corriente medida de la batería.
  wire signed [      31:0] I_bat_filt;  // Corriente filtrada de la batería.
  wire signed [      31:0] V_sc;  // Tensión medida del supercapacitor.
  wire signed [      31:0] V_sc_filt;  // Tensión filtrada del supercapacitor.
  wire signed [      31:0] V_bat;  // Tensión medida de la batería.
  wire signed [      31:0] V_bat_filt;  // Tensión filtrada de la batería.
  wire signed [      31:0] V_bus;  // Tensión medida del bus DC.
  wire signed [      31:0] V_bus_filt;  // Tensión filtrada del bus DC.

  // Señales de referencia
  wire signed [      31:0] I_sc_ref;  // Referencia de corriente para el convertidor 1 (SC).
  wire signed [      31:0] I_bat_ref;  // Referencia de corriente para el convertidor 2 (Batería).
  wire signed [      31:0] V_sc_ref;  // Referencia de tensión para el lazo del SC.
  wire signed [      31:0] V_bus_ref;  // Referencia de tensión para el bus DC.

  // Señales del lazo de control  
  wire signed [      31:0] I_sc_ref_pi;
  wire signed [      31:0] Isc_ref_input_pi;
  wire signed [      31:0] I_bat_ref_pi;
  wire signed [      31:0] Ibat_ref_input_pi;
  wire signed [      20:0] w_D_feedback1;
  wire signed [      20:0] w_D_feedback2;
  wire signed [      11:0] w_D_feedforward1;
  wire signed [      11:0] w_D_feedforward2;
  wire        [      11:0] d1;
  wire        [      11:0] d2;

  // Señales para visualización
  wire signed [      31:0] Var2Disp;  // Variable seleccionada para mostrar en los 7-segmentos.
  wire        [      15:0] V2D_abs;  // Valor absoluto de la variable a visualizar.
  wire                     V2D_sign;  // Signo de la variable a visualizar.
  wire        [       3:0] disp_sign;  // Dígito para mostrar el signo ('-' o nada).
  wire        [       3:0] disp_unit;  // Dígito para mostrar la unidad ('A' o 'U').

  // Señales para comunicación (UART/KLV)
  wire                     wr;  // Habilitación de escritura para el buffer de transmisión UART.
  wire        [       7:0] wr_data;  // Dato a transmitir por UART.
  wire        [       7:0] rd_data;  // Dato recibido por UART.
  wire                     rxDV;  // Indicador de dato válido recibido por UART.
  wire                     init_tx;  // Señal para iniciar una transmisión KLV.
  wire                     bytes_sent;  // Indicador de que un paquete KLV ha sido enviado.
  wire        [       7:0] Rx_command;  // Comando decodificado desde el paquete KLV recibido.
  wire        [       7:0] tx_ref;  // Comando de referencia a enviar en paquete KLV.
  wire        [(10*8)-1:0] wr_stream_klv;  // Buffer con el paquete KLV a transmitir.
  wire        [       7:0] klv_len;  // Longitud del paquete KLV.


  //=======================================================
  //  Lógica estructural y conexiones
  //=======================================================

  // Generación de reset del sistema 
  // Detecta el flanco de subida del pulsador KEY[1] para generar un pulso de reset.
  reg                      sig_dly;
  wire                     pe;

  always @(posedge MAX10_CLK1_50) begin
    sig_dly <= KEY[1];
  end

  assign pe = KEY[1] & ~sig_dly;

  assign reset_n = ~pe;

  //=======================================================
  //  Módulo de adquisición de datos (ADC)
  //=======================================================

  // Instanciación del core del ADC
  adc_qsys u0 (
      .clk_clk(MAX10_CLK1_50),
      .reset_reset_n(reset_n),
      .modular_adc_0_command_valid(command_valid),
      .modular_adc_0_command_channel(command_channel),
      .modular_adc_0_command_startofpacket(command_startofpacket),
      .modular_adc_0_command_endofpacket(command_endofpacket),
      .modular_adc_0_command_ready(command_ready),
      .modular_adc_0_response_valid(response_valid),
      .modular_adc_0_response_channel(response_channel),
      .modular_adc_0_response_data(response_data),
      .modular_adc_0_response_startofpacket(response_startofpacket),
      .modular_adc_0_response_endofpacket(response_endofpacket),
      .clock_bridge_sys_out_clk_clk(sys_clk)
  );

  // Lógica de control del ADC
  // Secuenciador que solicita continuamente la conversión de los canales del ADC.
  wire       command_valid;
  wire [4:0] command_channel;
  wire       command_startofpacket;
  wire       command_endofpacket;
  wire       command_ready;
  reg  [2:0] channel = 3'b000;

  assign command_startofpacket = 1'b1;
  assign command_endofpacket   = 1'b1;
  assign command_valid         = 1'b1;
  assign command_channel       = channel + 5'b00001;

  // Lógica de recepción de datos del ADC
  // Captura los datos de cada canal del ADC a medida que llegan.
  wire        response_valid;
  wire [ 4:0] response_channel;
  wire [11:0] response_data;
  wire        response_startofpacket;
  wire        response_endofpacket;
  reg  [11:0] ch1  /* synthesis noprune */;
  reg  [11:0] ch2  /* synthesis noprune */;
  reg  [11:0] ch3  /* synthesis noprune */;
  reg  [11:0] ch4  /* synthesis noprune */;
  reg  [11:0] ch5  /* synthesis noprune */;

    always @(posedge sys_clk) begin
        if (response_valid) begin
            case (channel)
                3'b000: begin ch5 <= response_data; channel <= 3'b001; end // Canal 5
                3'b001: begin ch1 <= response_data; channel <= 3'b010; end // Canal 1
                3'b010: begin ch2 <= response_data; channel <= 3'b011; end // Canal 2
                3'b011: begin ch3 <= response_data; channel <= 3'b100; end // Canal 3
                default: begin ch4 <= response_data; channel <= 3'b000; end // Canal 4
            endcase
        end
    end

  // Relojes PWM y Control
  pwm_clk PWM_CLK (
      .areset(~reset_n),
      .inclk0(MAX10_CLK1_50),
      .c0(pwm_clk),  // Reloj PWM Counter
      .c1(loop_clk)  // Reloj Loop Cálculo
  );

  //--------------------------------------------------------------------
  // Acondicionamiento y filtrado de señales
  //--------------------------------------------------------------------

  // Conversión de valores del ADC a punto fijo 
  conversion_corriente_sc adap_I1 (
      .i_conv_i(ch1),
      .o_conv_i(I_sc)
  );
  conversion_tension_carga adap_V1 (
      .i_conv_Vbus(ch2),
      .o_conv_Vbus(V_bus)
  );
  conversion_corriente_fp adap_I2 (
      .i_conv_i(ch3),
      .o_conv_i(I_bat)
  );
  conversion_tension_sc adap_V2 (
      .i_conv_Vsc(ch4),
      .o_conv_Vsc(V_sc)
  );
  conversion_tension_bat adap_Vbat (
      .i_conv_bat(ch5),
      .o_conv_bat(V_bat)
  );

  // Filtrado digital de las señales medidas
  iir_filter filtro_ch1 (
      .clk(loop_clk),
      .reset(~reset_n),
      .signal(I_sc),
      .filtered_signal(I_sc_filt)
  );
  iir_filter filtro_ch2 (
      .clk(loop_clk),
      .reset(~reset_n),
      .signal(V_bus),
      .filtered_signal(V_bus_filt)
  );
  iir_filter filtro_ch3 (
      .clk(loop_clk),
      .reset(~reset_n),
      .signal(I_bat),
      .filtered_signal(I_bat_filt)
  );
  iir_filter filtro_ch4 (
      .clk(loop_clk),
      .reset(~reset_n),
      .signal(V_sc),
      .filtered_signal(V_sc_filt)
  );
  iir_filter filtro_ch5 (
      .clk(loop_clk),
      .reset(~reset_n),
      .signal(V_bat),
      .filtered_signal(V_bat_filt)
  );

  //--------------------------------------------------------------------
  // Sistema de control
  //--------------------------------------------------------------------

  // Selección de la referencia para los lazos de corriente
  assign Isc_ref_input_pi  = (SW[3]) ? I_sc_ref_pi : I_sc_ref;
  assign Ibat_ref_input_pi = (SW[4]) ? I_bat_ref_pi : I_bat_ref;

  // Lazo de control de tensión del bus (genera referencia de corriente para convertidor 1)
  pi_gs_voltage PI_V_BUS (
      .clk(loop_clk),
      .reset_n(SW[3]),
      .gain_scheduling_en(SW[9]),
      .v_bus_ref(V_bus_ref),
      .v_bus(V_bus_filt),
      .i_sc(I_sc_filt),
      .control_action(I_sc_ref_pi)
  );

  // Lazo de control de corriente del convertidor 1 (SC)
  pi_current PI_I_SC (
      .clk(loop_clk),
      .reset_n(reset_n),
      .integral_action_en(1'b1),
      .current_ref(Isc_ref_input_pi),
      .current(I_sc_filt),
      .control_action(w_D_feedback1)
  );

  // Lazo de control de tensión de SC (genera referencia de corriente para convertidor 2)
  pi_voltage PI_V_SC (
      .clk(loop_clk),
      .reset(SW[4]),
      .v_sc_ref(V_sc_ref),
      .v_sc(V_sc_filt),
      .control_action(I_bat_ref_pi)
  );

  // Lazo de control de corriente del convertidor 2 (BAT)
  pi_current PI_I_BAT (
      .clk(loop_clk),
      .reset_n(reset_n),
      .integral_action_en(SW[8]),
      .current_ref(Ibat_ref_input_pi),
      .current(I_bat_filt),
      .control_action(w_D_feedback2)
  );

  // Prealimentación (feed-forward) para ambos convertidores
  feedforward_voltage FF_V_SC (
      .v_sc(V_sc_filt),
      .v_bus_ref(V_bus_ref),
      .enable(SW[5]),
      .control_action(w_D_feedforward1)
  );
  feedforward_voltage FF_V_BUS (
      .v_sc(V_bat_filt),
      .v_bus_ref(V_bus_ref),
      .enable(SW[5]),
      .control_action(w_D_feedforward2)
  );

  // Sumador para construir el ciclo de trabajo final
  duty_cycle_calculator D_1 (
      .duty_cycle_ff(w_D_feedforward1),
      .duty_cycle_fb(w_D_feedback1),
      .duty_cycle_final(d1)
  );
  duty_cycle_calculator D_2 (
      .duty_cycle_ff(w_D_feedforward2),
      .duty_cycle_fb(w_D_feedback2),
      .duty_cycle_final(d2)
  );

  //--------------------------------------------------------------------
  // Generación de PWM
  //--------------------------------------------------------------------

  pwm_generator PMW_1 (
      .pwm_clk(pwm_clk),
      .pwm_en(SW[6]),
      .duty_cycle(d1),
      .pwm_active(LEDR[6]),
      .pwm_low(pwm1A),
      .pwm_high(pwm1B)
  );
  pwm_generator PWM_2 (
      .pwm_clk(pwm_clk),
      .pwm_en(SW[7]),
      .duty_cycle(d2),
      .pwm_active(LEDR[7]),
      .pwm_low(pwm2A),
      .pwm_high(pwm2B)
  );


  //--------------------------------------------------------------------
  // Módulo de comunicación (UART/KLV)
  //--------------------------------------------------------------------

  // Receptor UART
  uart_rx #(
      .CLKS_PER_BIT(54)
  ) rx (
      .clk(MAX10_CLK1_50),
      .serial_data(ARDUINO_IO[0]),
      .data_valid(rxDV),
      .received_byte(rd_data)
  );

  // Decodificador de UART y gestión de referencias ---
  uart_rx_decoder RX_DECODER_INST (
      .clk(loop_clk),
      .clk_50(MAX10_CLK1_50),
      .reset_n(SW[8]),
      .ref_load(KEY[0]),
      .data_valid(rxDV),
      .ref_sent(bytes_sent),
      .received_byte(rd_data),
      .rx_command(Rx_command),
      .tx_ref(tx_ref),
      .i_sc_ref(I_sc_ref),
      .i_bat_ref(I_bat_ref),
      .v_sc_ref(V_sc_ref),
      .v_bus_ref(V_bus_ref)
  );

  // Empaquetador de datos en formato KLV para transmisión
  klv_packer KLV_PACK_INST (
      .clk(loop_clk),
      .reset_n(SW[8]),
      .data_command(Rx_command),
      .ref_command(tx_ref),
      .pack_trigger(bytes_sent),
      .i_sc(ch1),
      .v_sc(ch2),
      .i_bat(ch3),
      .v_bus(ch4),
      .i_sc_ref(I_sc_ref),
      .v_sc_ref(V_sc_ref),
      .i_bat_ref(I_bat_ref),
      .v_bus_ref(V_bus_ref),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .send_trigger(init_tx)
  );

  // Gestor de transmisión del paquete KLV
  klv_tx KLV_TX_INST (
      .clk(MAX10_CLK1_50),
      .reset_n(SW[8]),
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
      .clk(MAX10_CLK1_50),
      .data_valid(wr),
      .byte_to_send(wr_data),
      .tx_active(),
      .serial_data(ARDUINO_IO[1]),
      .tx_done()
  );

  //--------------------------------------------------------------------
  // Lógica de salidas y visualización
  //--------------------------------------------------------------------

  assign HEX5[7] = 1'b1;  // low active
  assign HEX4[7] = 1'b1;  // low active
  assign HEX3[7] = (Var2Disp < $signed(
          {16'sd100, 16'sd0}
      )) ? 1'b0 : 1'b1;  // low active 32'sb0000_0000_0110_0100_0000_0000_0000_0000
  assign HEX2[7] = (Var2Disp >= $signed(
          {16'sd100, 16'sd0}
      )) ? 1'b0 : 1'b1;  // low active 32'sb0000_0000_0110_0100_0000_0000_0000_0000
  assign HEX1[7] = 1'b1;  // low active
  assign HEX0[7] = ~SW[0];  // low active

  // Asignación de salidas PWM a los pines físicos
  assign ARDUINO_IO[13] = (SW[6]) ? pwm1B : 1'b0;  // 1-D_1
  assign ARDUINO_IO[12] = (SW[6]) ? pwm1A : 1'b0;  // D_1
  assign ARDUINO_IO[11] = (SW[7]) ? pwm2B : 1'b0;  // 1-D_2
  assign ARDUINO_IO[10] = (SW[7]) ? pwm2A : 1'b0;  // D_2

  // Multiplexor para seleccionar la variable a visualizar
  selector_display selector_Med_Ref (
      .clk(loop_clk),
      .sw (SW[2:0]),
      .in1(I_sc_filt),
      .in2(Isc_ref_input_pi),
      .in3(V_bus_filt),
      .in4(V_bus_ref),
      .in5(I_bat_filt),
      .in6(Ibat_ref_input_pi),
      .in7(V_sc_filt),
      .in8(V_sc_ref),
      .out(Var2Disp)
  );

	// Lógica para separar el valor absoluto y el signo
  abs_sign modulo_signo_I1 (
      .clk(loop_clk),
      .signed_in(Var2Disp),
      .abs_out(V2D_abs),
      .sign_out(V2D_sign)
  );

  // Generación de los dígitos para signo y unidad
  assign disp_sign = (V2D_sign) ? 4'he : 4'hf;
  assign disp_unit = (SW[1]) ? 4'hb : 4'ha;

  // Visualización en LED de depuración
  reloj reloj_ins (
      .clk_in (loop_clk),
      .clk_out(LEDR[9])
  );

  // Lógica para los displays de 7 segmentos
  // Decodifica el valor numérico (V2D_abs) en dígitos BCD y los muestra.
  seg7_decoder seg7_decoder_v (
      .clk (loop_clk),
      .seg7_digit(HEX4),
      .hex_digit((V2D_abs >> 4) / 1000)
  );

  seg7_decoder seg7_decoder_v_1 (
      .clk (loop_clk),
      .seg7_digit(HEX3),
      .hex_digit((V2D_abs >> 4) / 100 - ((V2D_abs >> 4) / 1000) * 10)
  );

  seg7_decoder seg7_decoder_v_2 (
      .clk (loop_clk),
      .seg7_digit(HEX2),
      .hex_digit((V2D_abs >> 4) / 10 - ((V2D_abs >> 4) / 100) * 10)
  );

  seg7_decoder seg7_decoder_v_3 (
      .clk (loop_clk),
      .seg7_digit(HEX1),
      .hex_digit((V2D_abs >> 4) - ((V2D_abs >> 4) / 10) * 10)
  );

  seg7_decoder seg7_decoder_v_4 (
      .clk (loop_clk),
      .seg7_digit(HEX5),
      .hex_digit(disp_sign)
  );

  seg7_decoder seg7_decoder_v_A (
      .clk (loop_clk),
      .seg7_digit(HEX0),
      .hex_digit(disp_unit)
  );

endmodule
