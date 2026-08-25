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
//       c) Comando de configuración (0x1F): Inicia un proceso para recibir un
//          byte de dirección y 4 bytes de valor, que escriben un registro de
//          configuración del control. Ver CONFIG_CMD y CFG_ADDR_FLAGS.
//     - Gestiona un protocolo de handshake con el transmisor a través de las
//       señales `tx_ref` y `ref_sent`.
//
// 2.  Gestión y actualización de referencias (en dominio `clk`):
//     - Las nuevas referencias recibidas se almacenan en registros temporales
//       (ej. `i_sc_ref`).
//     - Las referencias de salida se aplican en cuanto la FSM termina de
//       recibirlas. Antes hacía falta además un flanco en `ref_load` (KEY[0]);
//       ese pulsador se eliminó para que la interfaz gráfica sea el único
//       lugar donde se opera. El doble buffer se mantiene, pero ahora lo
//       dispara un bit de aviso interno en vez de una acción del operador.
//     - **Rampa de Tensión (Slew Rate):** Para evitar cambios bruscos en el sistema,
//       la referencia `v_bus_ref` no se actualiza instantáneamente. En su lugar,
//       se incrementa o decrementa gradualmente hacia el nuevo valor objetivo
//       en cada ciclo de `clk`. Quitar KEY[0] no afecta a esta rampa: sigue
//       siendo el limitador de pendiente de la referencia del bus.
//
// @port      clk       		 - Entrada,  1-bit, Reloj del lazo de control, usado para la lógica de actualización de referencias.
// @port      clk_50     		 - Entrada,  1-bit, Reloj principal del sistema, usado para la FSM que interactúa con la UART.
// @port      reset_n  		   - Entrada,  1-bit, Reset síncrono activo en bajo. Con las comunicaciones siempre
//                                              habilitadas queda fijo en alto, y el estado de arranque lo dan
//                                              los valores iniciales de cada registro.
// @port      data_valid     - Entrada,  1-bit, Pulso de "Dato Válido" desde el `uart_rx`, indica que hay un nuevo byte en `received_byte`.
// @port      received_byte  - Entrada,  8-bit, El byte de datos recibido desde la UART.
// @port      ref_sent   		 - Entrada,  1-bit, Señal de handshake desde el transmisor, indica que una referencia solicitada ha sido enviada.
// @port      rx_command		 - Salida ,  8-bit, Comando simple decodificado para ser usado por otros módulos del sistema.
// @port      tx_ref  		   - Salida ,  8-bit, Comando a ser enviado por el transmisor, usado para solicitar o confirmar datos.
// @port      control_config  - Salida ,  8-bit, Palabra de configuración del control (registro 0x00), ya sincronizada
//                                              al dominio de `clk`. Se conecta directamente al bus del mismo
//                                              nombre de control_subsystem.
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
    input  wire        data_valid           ,
    input  wire [ 7:0] received_byte        ,
    input  wire        ref_sent             ,
    output reg  [ 7:0] rx_command    = 8'b0 ,
    output reg  [ 7:0] tx_ref        = 8'b0 ,
    output reg  [ 7:0] control_config = 8'b0,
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
  localparam READ_ADDR0    = 8'b1000_0110;  // Esperando el byte de dirección de configuración
  localparam READ_ADDR1    = 8'b1000_0111;  // Capturando el byte de dirección de configuración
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

  // Escritura de un registro de configuración: 0x1F, dirección, 4 bytes de
  // valor (big endian). El byte de etiqueta está fuera del rango 0-15 de los
  // comandos existentes, así que no colisiona con ninguno.
  //
  // Los cuatro bytes de valor se reciben con los mismos estados que una
  // referencia; CONFIG_MARKER es el valor que toma case_command_aux para
  // distinguir un caso del otro al momento de asignar. Nunca puede
  // confundirse con un comando de referencia real, que vale entre 8 y 11.
  localparam CONFIG_CMD    = 8'h1F;
  localparam CONFIG_MARKER = 8'hFF;

  // Mapa de registros de configuración. Sólo la dirección 0 está implementada;
  // el resto queda reservado para las ganancias de los controladores, de modo
  // que agregarlas más adelante no obligue a tocar el protocolo otra vez.
  //
  // Registro 0x00 - palabra de configuración del control. Sus bits están
  // alineados uno a uno con el bus control_config de control_subsystem, para
  // que no haya que reordenarlos en ningún lado:
  //   bit 0     reservado: selector PI/STC (sin efecto mientras USE_STC = 0)
  //   bit 1     cascada del convertidor 1 (PI de tensión del bus)
  //   bit 2     cascada del convertidor 2 (PI de tensión de los SC)
  //   bit 3     prealimentación (feedforward)
  //   bits 4-6  sin uso
  //   bit 7     gain scheduling
  localparam CFG_ADDR_FLAGS = 8'h00;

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
  // Con las comunicaciones siempre habilitadas la rama de reset ya no se
  // ejecuta en operación normal, así que cada registro necesita un valor
  // inicial explícito: es el que toma del bitstream al arrancar la FPGA.
  reg  [ 7:0] case_command_aux = 8'b0;  // Almacena el tipo de referencia que se está actualizando
  reg  [ 7:0] case_command     = IDLE;
  reg  [ 1:0] data_counter     = 2'b0;  // Contador para los 4 bytes de una referencia
  reg  [23:0] data_temp       = 24'b0;  // Búfer para los 3 primeros bytes de una referencia
  reg         sent             = 1'b0;
  reg  [22:0] byte_timer      = 23'b0;  // Vigila la llegada de los bytes de una referencia
  reg  [ 7:0] cfg_addr         = 8'b0;  // Dirección del registro de configuración en curso
  reg  [31:0] cfg_flags       = 32'b0;  // Registro 0x00, en el dominio de clk_50

  // Búferes temporales para las nuevas referencias (dominio clk_50)
  reg  [31:0] I_sc_ref  = 32'b0;
  reg  [31:0] I_bat_ref = 32'b0;
  reg  [31:0] V_sc_ref  = 32'b0;
  reg  [31:0] V_bus_ref = 32'b0;

  // Cruce de dominio de clk_50 a clk.
  //
  // Antes las referencias se aplicaban con un flanco de KEY[0], y era la
  // demora humana entre el último byte y el pulsador lo que garantizaba que
  // los registros sombra estuvieran quietos al muestrearlos. Sin ese pulsador
  // hace falta el equivalente explícito: la FSM invierte un bit de aviso al
  // terminar de escribir, ese único bit cruza por dos flip-flops y el flanco
  // resultante es el que dispara la carga. Cuando el flanco se detecta, el
  // dato lleva al menos dos ciclos de clk (unos 8 us, ~400 ciclos de clk_50)
  // sin cambiar, así que no puede leerse mezclado.
  reg         ref_toggle   = 1'b0;  // Se invierte al completar una referencia (dominio clk_50)
  reg         cfg_toggle   = 1'b0;  // Se invierte al completar una configuración (dominio clk_50)
  reg         ref_tog_meta = 1'b0;
  reg         ref_tog_sync = 1'b0;
  reg         ref_tog_prev = 1'b0;
  reg         cfg_tog_meta = 1'b0;
  reg         cfg_tog_sync = 1'b0;
  reg         cfg_tog_prev = 1'b0;
  wire        pe                 ;  // Pulso de carga de referencias, un ciclo de clk

  // Lógica de rampa (dominio clk)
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
      cfg_addr     <= 8'b0 ;
      cfg_flags    <= 32'b0;
    end else if ((case_command == READ_REF0 || case_command == READ_REF1 ||
                  case_command == ASSIGN_REF0 || case_command == ASSIGN_REF1 ||
                  case_command == READ_ADDR0 || case_command == READ_ADDR1) &&
                 byte_timer >= BYTE_TIMEOUT) begin
      // Referencia truncada: se descarta y se vuelve a IDLE.
      case_command <= IDLE ;
      data_counter <= 2'b00;
      byte_timer   <= 23'b0;
    end else begin
      // El temporizador corre mientras se espera un byte de referencia y se
      // reinicia con cada byte que llega.
      if (case_command == READ_REF0 || case_command == READ_REF1 ||
          case_command == ASSIGN_REF0 || case_command == ASSIGN_REF1 ||
          case_command == READ_ADDR0 || case_command == READ_ADDR1)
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
            end else if (received_byte == CONFIG_CMD) begin
              // Escritura de configuración: siguen la dirección y 4 bytes de
              // valor. No se toca rx_command ni tx_ref, así que una
              // configuración enviada en medio de una transmisión no la corta.
              case_command_aux <= CONFIG_MARKER                    ;
              case_command     <= READ_ADDR0                       ;
              data_counter     <= 2'b00                            ;
              data_temp        <= 24'b0000_0000_0000_0000_0000_0000;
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

        // Captura del byte de dirección de una escritura de configuración.
        // Sigue el mismo patrón de dos estados que el resto: uno espera el
        // flanco de data_valid y el otro toma el dato cuando vuelve a cero.
        READ_ADDR0: begin
          if (data_valid == 1) case_command <= READ_ADDR1;
          else case_command <= READ_ADDR0;
        end

        READ_ADDR1: begin
          if (data_valid == 0) begin
            cfg_addr     <= received_byte;
            case_command <= READ_REF0    ;  // Los 4 bytes de valor van por el camino común
          end else case_command <= READ_ADDR1;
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
              i_sc_ref_case : begin
                I_sc_ref   <= {data_temp, received_byte};
                ref_toggle <= ~ref_toggle               ;
              end
              i_bat_ref_case: begin
                I_bat_ref  <= {data_temp, received_byte};
                ref_toggle <= ~ref_toggle               ;
              end
              v_sc_ref_case : begin
                V_sc_ref   <= {data_temp, received_byte};
                ref_toggle <= ~ref_toggle               ;
              end
              v_bus_ref_case: begin
                V_bus_ref  <= {data_temp, received_byte};
                ref_toggle <= ~ref_toggle               ;
              end
              CONFIG_MARKER : begin
                // Una dirección no implementada se descarta en silencio: el
                // aviso igual se emite, de modo que el otro dominio no queda
                // esperando por una escritura que nunca va a llegar.
                if (cfg_addr == CFG_ADDR_FLAGS)
                  cfg_flags <= {data_temp, received_byte};
                cfg_toggle <= ~cfg_toggle;
              end
            endcase
            case_command <= IDLE;
          end else case_command <= ASSIGN_REF1;
        end

        default: case_command <= IDLE;
      endcase
    end
  end

  //------------------------------------------------------------------
  // Cruce de dominio y aplicación de lo recibido (sincronizado con clk)
  //------------------------------------------------------------------

  // El esquema supone que entre dos escrituras completas pasan al menos dos
  // ciclos de clk. Si dos avisos se invirtieran dentro del mismo ciclo el bit
  // volvería a su valor anterior y no habría flanco que detectar. La escritura
  // más corta del protocolo son cinco bytes, unos 54 us a 921600 baudios, más
  // de diez veces el período de clk, así que no puede ocurrir por la UART.
  always @(posedge clk) begin
    ref_tog_meta <= ref_toggle  ;
    ref_tog_sync <= ref_tog_meta;
    ref_tog_prev <= ref_tog_sync;
    cfg_tog_meta <= cfg_toggle  ;
    cfg_tog_sync <= cfg_tog_meta;
    cfg_tog_prev <= cfg_tog_sync;

    // La configuración se copia en el flanco de su propio aviso, de forma que
    // una escritura de referencia no la vuelve a muestrear ni al revés.
    //
    // El reset se atiende acá y no en el dominio de clk_50 porque este es el
    // registro que ve el control: si sólo se limpiara cfg_flags, la salida
    // seguiría entregando el valor viejo hasta la escritura siguiente.
    if (~reset_n) control_config <= 8'b0;
    else if (cfg_tog_sync ^ cfg_tog_prev) control_config <= cfg_flags[7:0];
  end

  // Un flanco en cualquier sentido del bit de aviso es una referencia nueva.
  assign pe = ref_tog_sync ^ ref_tog_prev;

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
