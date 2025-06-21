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
// @module    Rx_decoder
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
//       (ej. `Isc_ref`).
//     - Las referencias de salida (`Isc_ref`, `Vbus_ref`, etc.) solo se actualizan
//       cuando se detecta un flanco de subida en la señal `ref_load`. Esto
//       implementa un mecanismo de doble buffer para una actualización atómica.
//     - **Rampa de Tensión (Slew Rate):** Para evitar cambios bruscos en el sistema,
//       la referencia `Vbus_ref` no se actualiza instantáneamente. En su lugar,
//       se incrementa o decrementa gradualmente hacia el nuevo valor objetivo
//       en cada ciclo de `clk`.
//
// @port      clk        - Entrada, 1-bit,  Reloj del lazo de control, usado para la lógica de actualización de referencias.
// @port      clk_50     - Entrada, 1-bit,  Reloj principal del sistema, usado para la FSM que interactúa con la UART.
// @port      reset_n    - Entrada, 1-bit,  Reset síncrono (al `clk`) activo en bajo. **Solo resetea la lógica de actualización de referencias**.
// @port      ref_load   - Entrada, 1-bit,  Pulso de carga. Un flanco de subida en esta señal aplica las referencias temporales a las salidas.
// @port      dvrx       - Entrada, 1-bit,  Pulso de "Dato Válido" desde el `uart_rx`, indica que hay un nuevo byte en `Rx_data`.
// @port      Rx_data    - Entrada, 8-bit,  El byte de datos recibido desde la UART.
// @port      ref_sent   - Entrada, 1-bit,  Señal de handshake desde el transmisor, indica que una referencia solicitada ha sido enviada.
// @port      rx_command - Salida,  8-bit,  Comando simple decodificado para ser usado por otros módulos del sistema.
// @port      tx_ref     - Salida,  8-bit,  Comando a ser enviado por el transmisor, usado para solicitar o confirmar datos.
// @port      Isc_ref    - Salida,  32-bit, Referencia de corriente final para el lazo del supercapacitor.
// @port      Ibat_ref   - Salida,  32-bit, Referencia de corriente final para el lazo de la batería.
// @port      Vsc_ref    - Salida,  32-bit, Referencia de tensión final para el lazo del supercapacitor.
// @port      Vbus_ref   - Salida,  32-bit, Referencia de tensión final para el lazo del bus DC (con rampa controlada).
//======================================================================
`timescale 1ns / 1ps

module Rx_decoder (
    input wire clk,
    input wire clk_50,
    input wire reset_n,
    input wire ref_load,
    input wire dvrx,
    input wire [7:0] Rx_data,
    input wire ref_sent,
    output reg [7:0] rx_command,
    output reg [7:0] tx_ref,
    output reg [31:0] Isc_ref = 32'b0,
    output reg [31:0] Ibat_ref = 32'b0,
    output reg [31:0] Vsc_ref = 32'b0,
    output reg [31:0] Vbus_ref = 32'b0
);
    
	 //------------------------------------------------------------------
    // Definiciones de estados y comandos del protocolo
    //------------------------------------------------------------------
    
	 // Estados de la FSM de recepción
    localparam IDLE          = 8'b1000_0000; // Esperando un nuevo byte
    localparam WAIT_NEW_DATA = 8'b1000_0001; // Procesando el byte recibido
    localparam READ_REF0     = 8'b1000_0010; // Esperando el siguiente byte de una referencia
    localparam READ_REF1     = 8'b1000_0011; // Capturando el byte de la referencia
    localparam ASSIGN_REF0   = 8'b1000_0100; // Esperando el último byte de la referencia
    localparam ASSIGN_REF1   = 8'b1000_0101; // Asignando el valor completo de 32 bits
    localparam REF           = 8'b1000_1111; // Estado de handshake para transmisión

    // Códigos de comando para actualizar referencias
    localparam Isc_ref_case  = 8'b0000_1000;  // Comando 8
    localparam Ibat_ref_case = 8'b0000_1001;  // Comando 9
    localparam Vsc_ref_case  = 8'b0000_1010;  // Comando 10
    localparam Vbus_ref_case = 8'b0000_1011;  // Comando 11
	 
    //------------------------------------------------------------------
    // Registros internos
    //------------------------------------------------------------------
    // FSM y búferes de datos (dominio clk_50)
    reg [7:0]  case_command_aux; // Almacena el tipo de referencia que se está actualizando
    reg [7:0]  case_command = IDLE;
    reg [1:0]  data_counter;     // Contador para los 4 bytes de una referencia
    reg [23:0] data_temp;        // Búfer para los 3 primeros bytes de una referencia
    reg        sent;

    // Búferes temporales para las nuevas referencias (dominio clk_50)
    reg [31:0] I_sc_ref = 32'b0;
    reg [31:0] I_bat_ref = 32'b0;
    reg [31:0] V_sc_ref = 32'b0;
    reg [31:0] V_bus_ref = 32'b0;

   // Lógica de actualización y rampa (dominio clk)
    reg        sig_dly;
    wire       pe;
    reg        change_ref = 1'b0; // Bandera para activar la rampa de Vbus_ref
    reg [7:0]  count = 0;
	 reg [31:0] step = 0.001 * (2 ** 20);  // 200*0.000005

    //------------------------------------------------------------------
    // FSM de decodificación de protocolo (Sincronizada con clk_50)
    //------------------------------------------------------------------
	 
  always @(posedge clk_50) begin
    case (case_command)
      IDLE: begin
        if (dvrx == 1) begin
          case_command <= WAIT_NEW_DATA;
        end else if (dvrx == 0 && ref_sent == 1) case_command <= IDLE;
      end

      WAIT_NEW_DATA: begin
        if (dvrx == 0) begin
          if (Rx_data <= 8'b0000_0111) begin
            rx_command <= Rx_data;
            tx_ref <= 8'b0000_0000;
            case_command <= IDLE;
          end else if (Rx_data <= 8'b0000_1011) begin
            tx_ref <= 8'b0000_0000;
            case_command_aux <= Rx_data;
            case_command <= READ_REF0;
            data_counter <= 2'b00;
            data_temp <= 24'b0000_0000_0000_0000_0000_0000;
          end else begin
            tx_ref <= Rx_data;
            sent <= 1'b0;
            case_command <= REF;
          end
        end else case_command <= WAIT_NEW_DATA;
      end

      REF: begin
        if (ref_sent == 1) begin
          sent <= 1'b1;
        end else if (sent == 1'b1 && ref_sent == 0) begin
          tx_ref <= 8'b0000_0000;
          case_command <= IDLE;
        end else if (ref_sent == 0) begin
          case_command <= REF;
        end
      end

      READ_REF0: begin
        if (dvrx == 1) case_command <= READ_REF1;
        else case_command <= READ_REF0;
      end

      READ_REF1: begin
        if (dvrx == 0) begin
          data_temp[23-8*data_counter-:8] <= Rx_data;
          data_counter <= data_counter + 2'b01;
          if (data_counter == 2'b10) case_command <= ASSIGN_REF0;
          else case_command <= READ_REF0;
        end else case_command <= READ_REF1;
      end


      ASSIGN_REF0: begin
        if (dvrx == 1) case_command <= ASSIGN_REF1;
        else case_command <= ASSIGN_REF0;
      end


      ASSIGN_REF1: begin
        if (dvrx == 0) begin
          case (case_command_aux)
            Isc_ref_case:  I_sc_ref <= {data_temp, Rx_data};
            Ibat_ref_case: I_bat_ref <= {data_temp, Rx_data};
            Vsc_ref_case:  V_sc_ref <= {data_temp, Rx_data};
            Vbus_ref_case: V_bus_ref <= {data_temp, Rx_data};
          endcase
          case_command <= IDLE;
        end else case_command <= ASSIGN_REF1;
      end

      default: case_command <= IDLE;
    endcase
  end

  always @(posedge clk) begin
    if (~reset_n) sig_dly <= 0;

    sig_dly <= ref_load;
  end

  assign pe = ref_load & ~sig_dly;

  always @(posedge clk) begin
    if (~reset_n) begin
      Isc_ref  <= 32'b0;
      Ibat_ref <= 32'b0;
      Vsc_ref  <= 32'b0;
      Vbus_ref <= 32'b0;
    end else if (pe) begin
      Isc_ref <= I_sc_ref;
      Ibat_ref <= I_bat_ref;
      Vsc_ref <= V_sc_ref;
      change_ref <= 1'b1;
      count <= 8'b0;
    end else if (change_ref) begin
      if (Vbus_ref - V_bus_ref < step || V_bus_ref - Vbus_ref < step) begin
        Vbus_ref   <= V_bus_ref;
        change_ref <= 1'b0;
      end else if ((V_bus_ref - Vbus_ref > step) && (Vbus_ref < V_bus_ref)) begin
        Vbus_ref <= Vbus_ref + step;
        count <= count + 8'b1;
      end else if ((Vbus_ref - V_bus_ref > step) && (Vbus_ref > V_bus_ref)) begin
        Vbus_ref <= Vbus_ref - step;
        count <= count + 8'b1;
      end else begin
        change_ref <= 1'b0;
      end
    end
  end
endmodule
