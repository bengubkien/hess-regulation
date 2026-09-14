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
// @port      MAX10_CLK1_50   - Input,  1-bit,  Reloj principal del sistema (50 MHz). Usado para la lógica, ADC y UART.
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
//                                              - KEY[0]: Sin uso. Antes cargaba las referencias recibidas por
//                                                        UART; ahora se aplican solas al terminar de recibirse.
//                                              - KEY[1]: Reset manual del sistema (activo en bajo).
//
// @portgroup LEDs de estado
// @port      LEDR            - Output, 10-bit, LEDs indicadores.
//                                              - LEDR[7]: Indica si el PWM del convertidor 2 está activo.
//                                              - LEDR[6]: Indica si el PWM del convertidor 1 está activo.
//                                              - LEDR[9:8], LEDR[5:0]: Sin uso, forzados a 0. Antes LEDR[9]
//                                                        llevaba un heartbeat de loop_clk y el resto quedaba
//                                                        sin asignar, es decir a merced de lo que hiciera el
//                                                        sintetizador con una salida sin driver.
//
// @portgroup Switches de configuración
// @port      SW              - Input,  10-bit, Switches de la placa.
//
//                                              Toda la configuración del control (cascadas, feedforward,
//                                              gain-scheduling) se escribe desde la interfaz gráfica por UART.
//                                              En la placa quedan sólo las dos habilitaciones de PWM, que son
//                                              las que energizan las etapas de potencia y por eso no deben
//                                              depender del software, y el selector del display.
//
//                                              - SW[0]: Habilitación de la salida PWM 1 (0: deshabilitado, 1: habilitado).
//                                              - SW[1]: Habilitación de la salida PWM 2 (0: deshabilitado, 1: habilitado).
//                                              - SW[6:2]: Sin uso.
//                                              - SW[7]: Selección de visualización (0: medición, 1: referencia).
//                                              - SW[8]: Selección de variable (0: corriente, 1: tensión).
//                                              - SW[9]: Selección de convertidor para display (0: convertidor 1, 1: convertidor 2).
//
//                                              El selector del display quedó en el extremo opuesto a las
//                                              habilitaciones de PWM a propósito: es el grupo que se manipula
//                                              todo el tiempo durante un ensayo, y conviene que esté lejos de
//                                              los dos interruptores que nunca hay que tocar por accidente.
//
// @portgroup Interfaz externa (Arduino)
// @port      ARDUINO_IO      - Inout,  16-bit, Pines de propósito general conectados a un header tipo Arduino.
//                                              - ARDUINO_IO[13]: Salida PWM1B (1-D1), llave superior del convertidor 1.
//                                              - ARDUINO_IO[12]: Salida PWM1A (D1), llave inferior del convertidor 1.
//                                              - ARDUINO_IO[11]: Salida PWM2B (1-D2), llave superior del convertidor 2.
//                                              - ARDUINO_IO[10]: Salida PWM2A (D2), llave inferior del convertidor 2.
//                                              - ARDUINO_IO[1]:  Salida UART TX.
//                                              - ARDUINO_IO[0]:  Entrada UART RX.
//======================================================================

module boost (

    // Entradas de reloj
    input MAX10_CLK1_50,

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
    inout [15:0] ARDUINO_IO
);

  //=======================================================
  //  Declaraciones de señales internas (WIRE/REG)
  //=======================================================

  // Señales de reloj y reset
  wire pwm_clk;  // Reloj para contadores PWM.
  wire loop_clk;  // Reloj del lazo de control.
  wire reset_n;  // Reset del sistema, activo en bajo y largo.
  wire pll_reset;  // Reset del PLL, activo en alto y corto. Ver reset_controller.

  // Señales del convertidor
  wire signed [31:0] i_sc;  	// Corriente filtrada del supercapacitor.
  wire signed [31:0] i_bat;  // Corriente filtrada de la batería.
  wire signed [31:0] v_sc;  // Tensión filtrada del supercapacitor.
  wire signed [31:0] v_bat;  // Tensión filtrada de la batería.
  wire signed [31:0] v_bus;  // Tensión filtrada del bus DC.

  // Señales de referencia
  wire signed [31:0] i_sc_ref;
  wire signed [31:0] i_bat_ref;
  wire signed [31:0] v_sc_ref;
  wire signed [31:0] v_bus_ref;

  // Ciclo de trabajo calculado por el subsistema de control.
  wire        [11:0] d_1;
  wire        [11:0] d_2;

  // Referencias de corriente efectivamente usadas por los lazos internos
  // (para visualización cuando control_config[1]/[2] seleccionan el modo
  // PI-en-cascada).
  wire signed [31:0] isc_ref_display;
  wire signed [31:0] ibat_ref_display;

  // Configuración del control, escrita por la interfaz gráfica vía UART.
  wire        [15:0] control_config;

  // Señales de adquisición de datos
  wire        [11:0] adc_channel_1;
  wire        [11:0] adc_channel_2;
  wire        [11:0] adc_channel_3;
  wire        [11:0] adc_channel_4;
  wire        [11:0] adc_channel_5;

  //=======================================================
  //  Generación de reset
  //=======================================================

reset_controller RESET_CONTROLLER_INST (
    .clk(MAX10_CLK1_50),
    .manual_reset(KEY[1]),
    .pll_reset(pll_reset),
    .reset_n(reset_n)
);

  //=======================================================
  //  Generación de relojes del sistema
  //=======================================================

  // El PLL lleva su propio reset, corto. Con el del sistema no puede ser: se
  // mantiene en bajo hasta bastante despues de que el PLL enganche, y si eso
  // parara al PLL el dominio del lazo no tendria reloj con el que ver su
  // propio reset. Ver reset_controller.v.
  clk_generator CLK_GENERATOR_INST (
      .clk(MAX10_CLK1_50),
      .reset(pll_reset),
      .pwm_clk(pwm_clk),
      .loop_clk(loop_clk)
  );

  //=======================================================
  //  Subsistema de adquisición de datos (ADC)
  //=======================================================

  // Este bloque encapsula el IP del ADC y su lógica de control,
  // proporcionando directamente las lecturas de cada canal.
  acquisition_subsystem ACQUISITION_SUBSYSTEM_INST (
      .clk(MAX10_CLK1_50),
      .reset_n(reset_n),
      .sampling_clk(),
      .adc_channel_1(adc_channel_1),
      .adc_channel_2(adc_channel_2),
      .adc_channel_3(adc_channel_3),
      .adc_channel_4(adc_channel_4),
      .adc_channel_5(adc_channel_5)
  );

  //--------------------------------------------------------------------
  // Subsistema de acondicionamiento y filtrado de señales
  //--------------------------------------------------------------------

  // Este bloque toma las señales crudas del ADC, las convierte a unidades
  // físicas en punto fijo y las filtra para eliminar el ruido.
  processing_subsystem PROCESSING_SUBSYSTEM_INST (
      .clk           (loop_clk),
      .reset_n       (reset_n),
      .adc_ch_1_raw  (adc_channel_1),  // Corresponde a i_sc
      .adc_ch_2_raw  (adc_channel_2),  // Corresponde a v_bus
      .adc_ch_3_raw  (adc_channel_3),  // Corresponde a i_bat
      .adc_ch_4_raw  (adc_channel_4),  // Corresponde a v_sc
      .adc_ch_5_raw  (adc_channel_5),  // Corresponde a v_bat
      .i_sc_filtered (i_sc),
      .v_bus_filtered(v_bus),
      .i_bat_filtered(i_bat),
      .v_sc_filtered (v_sc),
      .v_bat_filtered(v_bat)
  );

  //--------------------------------------------------------------------
  // Subsistema de control
  //--------------------------------------------------------------------

  // Ganancias del Super-Twisting, desde los registros 0x20-0x23 hasta acá. Encendido: el juego sin desacoplamiento.
  wire signed [31:0] lambda_sc ;
  wire signed [31:0] alpha_sc  ;
  wire signed [31:0] lambda_bat;
  wire signed [31:0] alpha_bat ;

  // Y de vuelta: las que el control tiene efectivamente en uso, para que la
  // interfaz pueda mirar la ley adaptiva mientras trabaja.
  wire signed [31:0] lambda_sc_live ;
  wire signed [31:0] alpha_sc_live  ;
  wire signed [31:0] lambda_bat_live;
  wire signed [31:0] alpha_bat_live ;

  // Las superficies de deslizamiento, para la telemetría. Cero sin rama STC.
  wire signed [31:0] s_1_live;
  wire signed [31:0] s_2_live;

  // Este bloque encapsula toda la lógica de los lazos de control en cascada
  // y calcula los ciclos de trabajo finales para los PWM.
  control_subsystem CONTROL_SUBSYSTEM_INST (
      // Entradas de control y reloj
      .clk(loop_clk),
      .reset_n(reset_n),
      .control_config(control_config),

      // Las llaves del PWM, para que ningún controlador integre contra una
      // etapa que no está conmutando. Van crudas: control_subsystem las
      // sincroniza a loop_clk, que es donde las usa.
      .pwm_enable(SW[1:0]),

      // Ganancias del Super-Twisting, registros 0x20-0x23
      .lambda_sc (lambda_sc ),
      .alpha_sc  (alpha_sc  ),
      .lambda_bat(lambda_bat),
      .alpha_bat (alpha_bat ),

      // Las que quedan en uso, hacia los registros 0x24-0x27
      .lambda_sc_live (lambda_sc_live ),
      .alpha_sc_live  (alpha_sc_live  ),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live (alpha_bat_live ),

      // Entradas de señales medidas
      .i_sc (i_sc),
      .i_bat(i_bat),
      .v_sc (v_sc),
      .v_bat(v_bat),
      .v_bus(v_bus),

      // Entradas de referencias
      .i_sc_ref (i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref (v_sc_ref),
      .v_bus_ref(v_bus_ref),

      // Salidas de ciclo de trabajo
      .d_1(d_1),
      .d_2(d_2),

      // Las superficies que ve cada Super-Twisting, hacia la telemetría
      .s_1_live(s_1_live),
      .s_2_live(s_2_live),

      // Salidas para visualización
      .isc_ref_display (isc_ref_display),
      .ibat_ref_display(ibat_ref_display)
  );


  //--------------------------------------------------------------------
  // Subsistema de generación de PWM
  //--------------------------------------------------------------------
  
  // Este bloque toma los ciclos de trabajo calculados y genera las señales
  // físicas para controlar las etapas de potencia.
  pwm_subsystem PWM_SUBSYSTEM_INST (
      .duty_clk(loop_clk),
      .reset_n(reset_n),
      .pwm_clk(pwm_clk),
      .duty_cycle_1(d_1),
      .duty_cycle_2(d_2),
      .pwm_1_enable(SW[0]),
      .pwm_2_enable(SW[1]),
      .pwm_1_active_led(LEDR[6]),
      .pwm_2_active_led(LEDR[7]),
      .pwm_1_low(ARDUINO_IO[12]),
      .pwm_1_high(ARDUINO_IO[13]),
      .pwm_2_low(ARDUINO_IO[10]),
      .pwm_2_high(ARDUINO_IO[11])
  );


  //--------------------------------------------------------------------
  // Subsistema de comunicación
  //--------------------------------------------------------------------

  // Este bloque encapsula toda la lógica UART y KLV.
  communication_subsystem COMMUNICATION_SUBSYSTEM_INST (
      // Entradas de control y reloj
      .clk(MAX10_CLK1_50),
      .loop_clk(loop_clk),
      // Siempre habilitado: es el único camino por el que se configura el
      // control, así que apagarlo dejaría la placa sin forma de operarse.
      .enable(1'b1),

      // Interfaz física UART
      .uart_rx_pin(ARDUINO_IO[0]),
      .uart_tx_pin(ARDUINO_IO[1]),

      // Datos de entrada para transmitir
      .adc_channel_1(adc_channel_1),
      .adc_channel_2(adc_channel_2),
      .adc_channel_3(adc_channel_3),
      .adc_channel_4(adc_channel_4),
      .adc_channel_5(adc_channel_5),

      // Variables internas del control, para la telemetría seleccionable
      .s_1_live(s_1_live),
      .s_2_live(s_2_live),
      .d_1(d_1),
      .d_2(d_2),

      // Llaves del PWM, para publicarlas en el registro de estado
      .pwm_enable(SW[1:0]),

      // Salidas de referencias actualizadas
      .i_sc_ref (i_sc_ref),   // La salida actualiza el wire de la referencia
      .i_bat_ref(i_bat_ref),
      .v_sc_ref (v_sc_ref),
      .v_bus_ref(v_bus_ref),

      // Ganancias del Super-Twisting decodificadas desde UART
      .lambda_sc (lambda_sc ),
      .alpha_sc  (alpha_sc  ),
      .lambda_bat(lambda_bat),
      .alpha_bat (alpha_bat ),

      // Y las que el control tiene en uso, para publicarlas en 0x24-0x27
      .lambda_sc_live (lambda_sc_live ),
      .alpha_sc_live  (alpha_sc_live  ),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live (alpha_bat_live ),

      // Configuración del control decodificada desde UART
      .control_config(control_config)
  );

  //--------------------------------------------------------------------
  // Subsistema del display
  //--------------------------------------------------------------------

  // Este módulo gestiona toda la lógica de los display de 7 segmentos.
  display_subsystem DISPLAY_SUBSYSTEM_INST (
      .clk(loop_clk),
      .display_select(SW[9:7]),
      .unit_select(SW[8]),
      .decimal_point_select(SW[7]),
      .data_0(i_sc),
      .data_1(isc_ref_display),
      .data_2(v_bus),
      .data_3(v_bus_ref),
      .data_4(i_bat),
      .data_5(ibat_ref_display),
      .data_6(v_sc),
      .data_7(v_sc_ref),
      .display_hex_0(HEX0),
      .display_hex_1(HEX1),
      .display_hex_2(HEX2),
      .display_hex_3(HEX3),
      .display_hex_4(HEX4),
      .display_hex_5(HEX5)
  );

  //--------------------------------------------------------------------
  // LEDs sin uso
  //--------------------------------------------------------------------

  // Los únicos LEDs en uso son LEDR[7:6], que indican si cada PWM está activo
  // y los maneja pwm_subsystem. El resto se fuerza a 0 de forma explícita en
  // vez de dejarse sin asignar. El heartbeat de loop_clk que llevaba LEDR[9]
  // se retiró; heartbeat_divider queda en el repositorio por si hace falta,
  // pero fuera del .qsf, para que no se compile en cada build sin instanciar.
  assign LEDR[9:8] = 2'b0;
  assign LEDR[5:0] = 6'b0;

endmodule
