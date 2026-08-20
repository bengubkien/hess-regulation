//======================================================================
//
// @file       uart_rx_decoder.v
// @brief      Decodifica comandos recibidos por UART y gestiona la actualización
//             de las referencias para los lazos de control.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo opera en dos dominios de reloj (`clk` y `clk_50`).
//             Se debe prestar especial atención al cruce de dominios de reloj
//             (CDC) de las señales que interactúan entre la FSM y la lógica
//             de actualización de referencias.
//
//======================================================================


//======================================================================
// @module    uart_rx_decoder
// @brief     Decodificador de protocolo UART y gestor de referencias de control.
//
// @details
// Este módulo es el cerebro de la interfaz de comunicación y control. Realiza
// dos funciones críticas:
//
// 1.  Decodificación de protocolo (en dominio `clk_50`):
//     - Una máquina de estados procesa los bytes recibidos desde el `uart_rx`.
//     - Interpreta dos tipos de comandos:
//       a) Comandos simples (valores 0-7): Acciones directas que se emiten
//          en la salida `rx_command`.
//       b) Comandos de actualización de referencia (valores 8-11): Inician
//          un proceso para recibir 4 bytes adicionales que conforman un nuevo
//          valor de referencia de 32 bits.
//     - Gestiona un protocolo de handshake con el transmisor a través de las
//       señales `tx_ref` y `ref_sent`.
//
// 2.  Gestión y actualización de referencias (en dominio `clk`):
//     - Las nuevas referencias recibidas se almacenan en registros temporales
//       (ej. `i_sc_ref`).
//     - Las referencias de salida (`i_sc_ref`, `v_bus_ref`, etc.) solo se actualizan
//       cuando se detecta un flanco de subida en la señal `ref_load`. Esto
//       implementa un mecanismo de doble buffer para una actualización atómica.
//     - **Rampa de Tensión (Slew Rate):** Para evitar cambios bruscos en el sistema,
//       la referencia `v_bus_ref` no se actualiza instantáneamente. En su lugar,
//       se incrementa o decrementa gradualmente hacia el nuevo valor objetivo
//       en cada ciclo de `clk`.
//
// @port      clk       		 - Entrada,  1-bit, Reloj del lazo de control, usado para la lógica de actualización de referencias.
// @port      clk_50     		 - Entrada,  1-bit, Reloj principal del sistema, usado para la FSM que interactúa con la UART.
// @port      reset_n  		   - Entrada,  1-bit, Reset síncrono (al `clk`) activo en bajo. **Solo resetea la lógica de actualización de referencias**.
// @port      ref_load   		 - Entrada,  1-bit, Pulso de carga. Un flanco de subida en esta señal aplica las referencias temporales a las salidas.
// @port      data_valid     - Entrada,  1-bit, Pulso de "Dato Válido" desde el `uart_rx`, indica que hay un nuevo byte en `received_byte`.
// @port      received_byte  - Entrada,  8-bit, El byte de datos recibido desde la UART.
// @port      ref_sent   		 - Entrada,  1-bit, Señal de handshake desde el transmisor, indica que una referencia solicitada ha sido enviada.
// @port      rx_command		 - Salida ,  8-bit, Comando simple decodificado para ser usado por otros módulos del sistema.
// @port      tx_ref  		   - Salida ,  8-bit, Comando a ser enviado por el transmisor, usado para solicitar o confirmar datos.
// @port      i_sc_ref  		 - Salida , 32-bit, Referencia de corriente final para el lazo del supercapacitor.
// @port      i_bat_ref   	 - Salida , 32-bit, Referencia de corriente final para el lazo de la batería.
// @port      v_sc_ref   		 - Salida , 32-bit, Referencia de tensión final para el lazo del supercapacitor.
// @port      v_bus_ref   	 - Salida , 32-bit, Referencia de tensión final para el lazo del bus DC (con rampa controlada).
//======================================================================
`timescale 1ns / 1ps

module uart_rx_decoder (
    input  wire        clk                  ,
    input  wire        clk_50               ,
    input  wire        reset_n              ,
    input  wire        ref_load             ,
    input  wire        data_valid           ,
    input  wire [ 7:0] received_byte        ,
    input  wire        ref_sent             ,
    output reg  [ 7:0] rx_command           ,
    output reg  [ 7:0] tx_ref               ,
    output reg  [31:0] i_sc_ref      = 32'b0,
    output reg  [31:0] i_bat_ref     = 32'b0,
    output reg  [31:0] v_sc_ref      = 32'b0,
    output reg  [31:0] v_bus_ref     = 32'b0
);

  //------------------------------------------------------------------
  // Definiciones de estados y comandos del protocolo
  //------------------------------------------------------------------

  // Estados de la FSM de recepción
  localparam IDLE          = 8'b1000_0000;  // Esperando un nuevo byte
  localparam WAIT_NEW_DATA = 8'b1000_0001;  // Procesando el byte recibido
  localparam READ_REF0     = 8'b1000_0010;  // Esperando el siguiente byte de una referencia
  localparam READ_REF1     = 8'b1000_0011;  // Capturando el byte de la referencia
  localparam ASSIGN_REF0   = 8'b1000_0100;  // Esperando el último byte de la referencia
  localparam ASSIGN_REF1   = 8'b1000_0101;  // Asignando el valor completo de 32 bits
  localparam REF           = 8'b1000_1111;  // Estado de handshake para transmisión

  // Códigos de comando para actualizar referencias
  localparam i_sc_ref_case  = 8'b0000_1000;  // Comando 8
  localparam i_bat_ref_case = 8'b0000_1001;  // Comando 9
  localparam v_sc_ref_case  = 8'b0000_1010;  // Comando 10
  localparam v_bus_ref_case = 8'b0000_1011;  // Comando 11

  // Comandos de lectura de referencia aceptados (12 a 15). Cualquier byte por
  // encima de 15 no corresponde a ningún comando del protocolo: se ignora en
  // lugar de cargarse en tx_ref, que dejaba al empaquetador sin caso válido y
  // detenía la telemetría.
  localparam MAX_TX_REF_CMD = 8'b0000_1111;  // Comando 15

  // Tiempo máximo de espera entre bytes de una referencia.
  //
  // En el cable un byte tarda ~11 us a 921600 baudios, pero eso no acota el
  // hueco entre bytes: el anfitrión los entrega en transacciones USB separadas
  // y el adaptador serie retiene cada una entre 1 y 16 ms. Un timeout de 1 ms
  // abortaba toda carga de referencia legítima. 100 ms no lo alcanza ningún
  // envío real y sigue liberando la FSM enseguida ante una trama truncada.
  localparam BYTE_TIMEOUT = 23'd5000000;   // 100 ms a 50 MHz

  //------------------------------------------------------------------
  // Registros internos
  //------------------------------------------------------------------
  // FSM y búferes de datos (dominio clk_50)
  reg  [ 7:0] case_command_aux       ;  // Almacena el tipo de referencia que se está actualizando
  reg  [ 7:0] case_command     = IDLE;
  reg  [ 1:0] data_counter           ;  // Contador para los 4 bytes de una referencia
  reg  [23:0] data_temp              ;  // Búfer para los 3 primeros bytes de una referencia
  reg         sent                   ;
  reg  [22:0] byte_timer             ;  // Vigila la llegada de los bytes de una referencia

  // Búferes temporales para las nuevas referencias (dominio clk_50)
  reg  [31:0] I_sc_ref  = 32'b0;
  reg  [31:0] I_bat_ref = 32'b0;
  reg  [31:0] V_sc_ref  = 32'b0;
  reg  [31:0] V_bus_ref = 32'b0;

  // Lógica de actualización y rampa (dominio clk)
  reg         sig_dly                       ;
  wire        pe                            ;
  reg         change_ref = 1'b0             ;  // Bandera para activar la rampa de v_bus_ref
  reg  [ 7:0] count      = 0                ; 
  reg  [31:0] step       = 0.001 * (2 ** 20);  // 200*0.000005

  //------------------------------------------------------------------
  // FSM de decodificación de protocolo (Sincronizada con clk_50)
  //------------------------------------------------------------------

  always @(posedge clk_50) begin
    if (!reset_n) begin
      // Sin este reset la FSM no tenía forma de salir de un estado de espera:
      // un byte espurio en el rango 8-11 la dejaba aguardando bytes que nunca
      // llegaban y solo se recuperaba reprogramando la FPGA.
      case_command <= IDLE ;
      case_command_aux <= 8'b0;
      data_counter <= 2'b00;
      data_temp    <= 24'b0;
      sent         <= 1'b0 ;
      tx_ref       <= 8'b0 ;
      rx_command   <= 8'b0 ;
      byte_timer   <= 23'b0;
    end else if ((case_command == READ_REF0 || case_command == READ_REF1 ||
                  case_command == ASSIGN_REF0 || case_command == ASSIGN_REF1) &&
                 byte_timer >= BYTE_TIMEOUT) begin
      // Referencia truncada: se descarta y se vuelve a IDLE.
      case_command <= IDLE ;
      data_counter <= 2'b00;
      byte_timer   <= 23'b0;
    end else begin
      // El temporizador corre mientras se espera un byte de referencia y se
      // reinicia con cada byte que llega.
      if (case_command == READ_REF0 || case_command == READ_REF1 ||
          case_command == ASSIGN_REF0 || case_command == ASSIGN_REF1)
        byte_timer <= (data_valid) ? 23'b0 : byte_timer + 23'd1;
      else
        byte_timer <= 23'b0;

      case (case_command)
        IDLE: begin
          if (data_valid == 1) begin
            case_command <= WAIT_NEW_DATA;
          end else if (data_valid == 0 && ref_sent == 1) case_command <= IDLE;
        end

        WAIT_NEW_DATA: begin
          if (data_valid == 0) begin
            if (received_byte <= 8'b0000_0111) begin
              rx_command   <= received_byte;
              tx_ref       <= 8'b0000_0000 ;
              case_command <= IDLE         ;
            end else if (received_byte <= 8'b0000_1011) begin
              tx_ref           <= 8'b0000_0000                     ;
              case_command_aux <= received_byte                    ;
              case_command     <= READ_REF0                        ;
              data_counter     <= 2'b00                            ;
              data_temp        <= 24'b0000_0000_0000_0000_0000_0000;
            end else if (received_byte <= MAX_TX_REF_CMD) begin
              tx_ref       <= received_byte;
              sent         <= 1'b0         ;
              case_command <= REF          ;
            end else begin
              // Byte no reconocido (ruido en la línea RX): se descarta.
              case_command <= IDLE;
            end
          end else case_command <= WAIT_NEW_DATA;
        end

        REF: begin
          if (ref_sent == 1) begin
            sent <= 1'b1;
          end else if (sent == 1'b1 && ref_sent == 0) begin
            tx_ref       <= 8'b0000_0000;
            case_command <= IDLE        ;
          end else if (ref_sent == 0) begin
            case_command <= REF         ;
          end
        end

        READ_REF0: begin
          if (data_valid == 1) case_command <= READ_REF1;
          else case_command <= READ_REF0;
        end

        READ_REF1: begin
          if (data_valid == 0) begin
            data_temp[23-8*data_counter-:8] <= received_byte       ;
            data_counter                    <= data_counter + 2'b01;
            if (data_counter == 2'b10) case_command <= ASSIGN_REF0;
            else case_command   <= READ_REF0;
          end else case_command <= READ_REF1;
        end


        ASSIGN_REF0: begin
          if (data_valid == 1) case_command <= ASSIGN_REF1;
          else case_command <= ASSIGN_REF0;
        end


        ASSIGN_REF1: begin
          if (data_valid == 0) begin
            case (case_command_aux)
              i_sc_ref_case :  I_sc_ref <= {data_temp, received_byte};
              i_bat_ref_case: I_bat_ref <= {data_temp, received_byte};
              v_sc_ref_case :  V_sc_ref <= {data_temp, received_byte};
              v_bus_ref_case: V_bus_ref <= {data_temp, received_byte};
            endcase
            case_command <= IDLE;
          end else case_command <= ASSIGN_REF1;
        end

        default: case_command <= IDLE;
      endcase
    end
  end

  always @(posedge clk) begin
    if (~reset_n) sig_dly <= 0;
    sig_dly <= ref_load;
  end

  assign pe = ref_load & ~sig_dly;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_ref  <= 32'b0;
      i_bat_ref <= 32'b0;
      v_sc_ref  <= 32'b0;
      v_bus_ref <= 32'b0;
    end else if (pe) begin
      i_sc_ref   <= I_sc_ref ;
      i_bat_ref  <= I_bat_ref;
      v_sc_ref   <= V_sc_ref ;
      change_ref <= 1'b1     ;
      count      <= 8'b0     ;
    end else if (change_ref) begin
      if (v_bus_ref - V_bus_ref < step || V_bus_ref - v_bus_ref < step) begin
        v_bus_ref  <= V_bus_ref;
        change_ref <= 1'b0     ;
      end else if ((V_bus_ref - v_bus_ref > step) && (v_bus_ref < V_bus_ref)) begin
        v_bus_ref <= v_bus_ref + step;
        count     <= count     + 8'b1;
      end else if ((v_bus_ref - V_bus_ref > step) && (v_bus_ref > V_bus_ref)) begin
        v_bus_ref <= v_bus_ref - step;
        count     <= count     + 8'b1;
      end else begin
        change_ref <= 1'b0;
      end
    end
  end
endmodule
