//======================================================================
//
// @file       tb_uart_rx_decoder.v
// @brief      Testbench para el receptor de tramas de comando.
//
// @author     bengubkien
// @date       2026-08-26
//
//======================================================================

//======================================================================
// @module    tb_uart_rx_decoder
// @brief     Verifica el protocolo de tramas, el banco de registros y las
//            respuestas.
//
// @details
// Este testbench valida:
// 1. La trama de nueve bytes: sincronismo, CRC, y qué pasa cuando fallan.
// 2. El banco de registros: escrituras, lecturas, enmascarado y rechazos.
// 3. La respuesta: su formato KLV, su estado y su propio CRC.
// 4. Que el ruido en la línea RX no sea un comando. Ese es el defecto que el
//    protocolo viejo tenía y este existe para no tener: antes cualquier byte
//    entre 0 y 15 que llegara a la entrada era una orden.
// 5. La limitación de pendiente (slew rate) de la referencia del bus, que la
//    reescritura no debía tocar.
//
// El CRC lo calcula el propio testbench con una función escrita acá, no con
// el módulo que está probando. Los vectores fijos de más abajo son los mismos
// que están en `hess-gui/gui/serial_protocol/framing.py`, de modo que
// hay tres implementaciones que tienen que coincidir: la de Python, la de
// este archivo y la del RTL.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_uart_rx_decoder ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;    // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000;  // 5 us (200 kHz)

  //--------------------------------------------------------------------
  // Constantes del protocolo, iguales a las del DUT
  //--------------------------------------------------------------------
  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;
  localparam [7:0] ST_BAD_ADDR  = 8'h01;
  localparam [7:0] ST_BUSY      = 8'h05;
  localparam [7:0] ST_READ_ONLY = 8'h02;
  localparam [7:0] ST_BAD_OP    = 8'h03;
  localparam [7:0] ST_RANGE     = 8'h04;

  localparam [7:0] REG_CONFIG    = 8'h00;
  localparam [7:0] REG_STREAM    = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_TELEM_DRP = 8'h04;
  localparam [7:0] REG_I_SC_REF  = 8'h10;
  localparam [7:0] REG_I_BAT_REF = 8'h11;
  localparam [7:0] REG_V_SC_REF  = 8'h12;
  localparam [7:0] REG_V_BUS_REF = 8'h13;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_ALPHA_SC  = 8'h21;
  localparam [7:0] REG_LAMBDA_BT = 8'h22;
  localparam [7:0] REG_ALPHA_BT  = 8'h23;
  localparam [7:0] REG_STATUS    = 8'h70;

  // Ganancias de encendido, las mismas que trae el DUT por parámetro.
  //
  // Tienen que seguir a GAIN_LAMBDA_RST / GAIN_ALPHA_RST de uart_rx_decoder.v.
  // Se quedaron en 0.5 y 10 cuando el arreglo del integrador del
  // Super-Twisting movió las del RTL a 0.1 y 100, y estas cuatro
  // comprobaciones fallaban desde entonces.
  localparam [31:0] LAMBDA_RST = 32'h0000019A;  //   0.1 en En12
  localparam [31:0] ALPHA_RST  = 32'h00064000;  // 100.0 en En12

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         clk_50       ;
  reg         clk_loop     ;
  reg         reset_n      ;
  reg         data_valid   ;
  reg  [ 7:0] received_byte;
  reg         resp_ack     ;
  reg  [ 1:0] pwm_enable   ;
  reg  [31:0] lam_sc_live  ;
  reg  [31:0] alp_sc_live  ;
  reg  [31:0] lam_bt_live  ;
  reg  [31:0] alp_bt_live  ;

  reg  [15:0] telem_drops   ;

  wire        telem_run     ;
  wire [12:0] telem_sel     ;
  wire [95:0] resp_packet   ;
  wire        resp_req      ;
  wire [15:0] control_config;
  wire [31:0] i_sc_ref      ;
  wire [31:0] i_bat_ref     ;
  wire [31:0] v_sc_ref      ;
  wire [31:0] v_bus_ref     ;
  wire [31:0] lambda_sc     ;
  wire [31:0] alpha_sc      ;
  wire [31:0] lambda_bat    ;
  wire [31:0] alpha_bat     ;

  //--------------------------------------------------------------------
  // Infraestructura de prueba
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name     ;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // CRC-16/MODBUS, calculado acá y no con el módulo bajo prueba
  //--------------------------------------------------------------------
  function [15:0] crc_step;
    input [15:0] c;
    input [ 7:0] b;
    reg   [15:0] acc;
    integer      i  ;
    begin
      acc = c ^ {8'h00, b};
      for (i = 0; i < 8; i = i + 1) begin
        if (acc[0]) acc = (acc >> 1) ^ 16'hA001;
        else acc        = (acc >> 1)           ;
      end
      crc_step = acc;
    end
  endfunction

  function [15:0] frame_crc;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      c         = 16'hFFFF        ;
      c         = crc_step(c, SYNC);
      c         = crc_step(c, op  );
      c         = crc_step(c, addr);
      c         = crc_step(c, value[31:24]);
      c         = crc_step(c, value[23:16]);
      c         = crc_step(c, value[15: 8]);
      c         = crc_step(c, value[ 7: 0]);
      frame_crc = c;
    end
  endfunction

  // El CRC del paquete de respuesta, sobre los diez bytes que lo preceden.
  function [15:0] response_crc;
    input [ 7:0] op    ;
    input [ 7:0] status;
    input [ 7:0] addr  ;
    input [31:0] value ;
    reg   [15:0] c     ;
    begin
      c = 16'hFFFF;
      c = crc_step(c, 8'hFF);
      c = crc_step(c, 8'h4A);
      c = crc_step(c, op    );
      c = crc_step(c, status);
      c = crc_step(c, 8'h00 );
      c = crc_step(c, addr  );
      c = crc_step(c, value[31:24]);
      c = crc_step(c, value[23:16]);
      c = crc_step(c, value[15: 8]);
      c = crc_step(c, value[ 7: 0]);
      response_crc = c;
    end
  endfunction

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  uart_rx_decoder DUT (
      .clk           (clk_loop      ),
      .clk_50        (clk_50        ),
      .reset_n       (reset_n       ),
      .data_valid    (data_valid    ),
      .received_byte (received_byte ),
      .resp_ack      (resp_ack      ),
      .pwm_enable    (pwm_enable    ),
      .lambda_sc_live (lam_sc_live  ),
      .alpha_sc_live  (alp_sc_live  ),
      .lambda_bat_live(lam_bt_live  ),
      .alpha_bat_live (alp_bt_live  ),
      .telem_drops   (telem_drops   ),
      .telem_run     (telem_run     ),
      .telem_sel     (telem_sel     ),
      .resp_packet   (resp_packet   ),
      .resp_req      (resp_req      ),
      .control_config(control_config),
      .i_sc_ref      (i_sc_ref      ),
      .i_bat_ref     (i_bat_ref     ),
      .v_sc_ref      (v_sc_ref      ),
      .v_bus_ref     (v_bus_ref     ),
      .lambda_sc     (lambda_sc     ),
      .alpha_sc      (alpha_sc      ),
      .lambda_bat    (lambda_bat    ),
      .alpha_bat     (alpha_bat     )
  );

  //--------------------------------------------------------------------
  // Relojes
  //--------------------------------------------------------------------
  initial clk_50 = 1'b0;
  always #(CLK_50MHz_PERIOD / 2) clk_50 = ~clk_50;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD / 2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Emulación del empaquetador
  //--------------------------------------------------------------------
  // Toma la respuesta y la acusa, que es todo lo que klv_packer le debe al
  // decodificador. El handshake es de cuatro fases, así que el acuse baja
  // recién cuando baja el pedido.
  reg [95:0] captured       = 96'b0;
  reg        captured_valid = 1'b0 ;

  initial resp_ack   = 1'b0;
  initial pwm_enable  = 2'b00;
  initial telem_drops = 16'd0;
  initial lam_sc_live = LAMBDA_RST;
  initial alp_sc_live = ALPHA_RST ;
  initial lam_bt_live = LAMBDA_RST;
  initial alp_bt_live = ALPHA_RST ;

  always @(posedge clk_loop) begin
    if (resp_req && !resp_ack) begin
      captured       <= resp_packet;
      captured_valid <= 1'b1       ;
      resp_ack       <= 1'b1       ;
    end else if (!resp_req) begin
      resp_ack <= 1'b0;
    end
  end

  //--------------------------------------------------------------------
  // Estímulo
  //--------------------------------------------------------------------
  // uart_rx deja data_valid en alto un solo ciclo. El estímulo cambia en el
  // flanco de bajada para que esté quieto cuando el DUT lo muestrea.
  task send_byte;
    input [7:0] b;
    begin
      @(negedge clk_50);
      received_byte = b   ;
      data_valid    = 1'b1;
      @(negedge clk_50);
      data_valid = 1'b0;
      repeat (5) @(negedge clk_50);
    end
  endtask

  // Espera a que el decodificador entregue una respuesta, o se rinde.
  task wait_response;
    integer guard;
    begin
      guard = 0;
      while (!captured_valid && guard < 40) begin
        @(posedge clk_loop);
        guard = guard + 1;
      end
      @(posedge clk_loop);  // deja cerrar el handshake
      @(posedge clk_loop);
    end
  endtask

  // Una trama entera, con su CRC bien calculado, y la espera de la respuesta.
  // El anfitrión hace lo mismo: manda y espera, con una transacción a la vez.
  task send_frame;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      captured_valid = 1'b0;
      c              = frame_crc(op, addr, value);
      send_byte(SYNC        );
      send_byte(op          );
      send_byte(addr        );
      send_byte(value[31:24]);
      send_byte(value[23:16]);
      send_byte(value[15: 8]);
      send_byte(value[ 7: 0]);
      send_byte(c[ 7:0]     );  // CRC, byte bajo primero
      send_byte(c[15:8]     );
      wait_response;
    end
  endtask

  // Igual, pero con el CRC roto a propósito.
  task send_bad_frame;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    reg   [15:0] c    ;
    begin
      captured_valid = 1'b0;
      c              = frame_crc(op, addr, value) ^ 16'h0001;
      send_byte(SYNC        );
      send_byte(op          );
      send_byte(addr        );
      send_byte(value[31:24]);
      send_byte(value[23:16]);
      send_byte(value[15: 8]);
      send_byte(value[ 7: 0]);
      send_byte(c[ 7:0]     );
      send_byte(c[15:8]     );
      repeat (4) @(posedge clk_loop);
    end
  endtask

  // Espera a que el cruce de dominio aplique lo que se escribió.
  task wait_apply;
    begin
      repeat (4) @(posedge clk_loop);
    end
  endtask

  //--------------------------------------------------------------------
  // Descomposición del paquete de respuesta
  //--------------------------------------------------------------------
  wire [ 7:0] resp_hdr    = captured[95:88];
  wire [ 7:0] resp_keylen = captured[87:80];
  wire [ 7:0] resp_op     = captured[79:72];
  wire [ 7:0] resp_status = captured[71:64];
  wire [ 7:0] resp_addr_h = captured[63:56];
  wire [ 7:0] resp_addr   = captured[55:48];
  wire [31:0] resp_value  = captured[47:16];
  wire [15:0] resp_crc_rx = {captured[7:0], captured[15:8]};  // llega bajo primero

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1: Receptor de tramas de comando");
    $display("========================================");

    data_valid    = 1'b0;
    received_byte = 8'b0;
    reset_n       = 1'b0;
    repeat (10) @(posedge clk_50);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);

    //------------------------------------------------------------------
    // 0. El CRC del testbench contra los vectores de framing.py
    //------------------------------------------------------------------
    check("vector AA 01 00 00 00 00 04 -> 0x1811",
          frame_crc(8'h01, 8'h00, 32'h00000004) == 16'h1811);
    check("vector AA 02 13 00 00 00 00 -> 0x2B95",
          frame_crc(8'h02, 8'h13, 32'h00000000) == 16'h2B95);
    check("vector AA 01 13 01 80 00 00 -> 0x0C95",
          frame_crc(8'h01, 8'h13, 32'h01800000) == 16'h0C95);
    check("vector de respuesta -> 0x98CA",
          response_crc(8'h01, 8'h00, 8'h00, 32'h00000004) == 16'h98CA);

    //------------------------------------------------------------------
    // 1. Estado inicial
    //------------------------------------------------------------------
    check("control_config arranca en cero", control_config == 16'h0000);
    check("la telemetria arranca parada", telem_run == 1'b0);
    check("la seleccion arranca vacia",   telem_sel == 13'b0);

    //------------------------------------------------------------------
    // 2. Escritura de la palabra de configuración
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000008E);
    wait_apply;
    check("hay respuesta a una escritura", captured_valid == 1'b1);
    check("control_config toma el valor escrito", control_config == 16'h008E);
    check("la respuesta lleva la cabecera KLV", resp_hdr == 8'hFF);
    check("la respuesta es clave 4, longitud 10", resp_keylen == 8'h4A);
    check("la respuesta repite la operacion", resp_op == OP_WRITE);
    check("la respuesta dice OK", resp_status == ST_OK);
    check("la direccion alta es cero", resp_addr_h == 8'h00);
    check("la respuesta repite la direccion", resp_addr == REG_CONFIG);
    check("la respuesta trae el valor aplicado", resp_value == 32'h0000008E);
    check("el CRC de la respuesta es correcto",
          resp_crc_rx == response_crc(OP_WRITE, ST_OK, REG_CONFIG, 32'h0000008E));

    //------------------------------------------------------------------
    // 3. Lectura de la configuración
    //------------------------------------------------------------------
    send_frame(OP_READ, REG_CONFIG, 32'h00000000);
    check("una lectura devuelve lo escrito", resp_value == 32'h0000008E);
    check("la lectura contesta OK", resp_status == ST_OK);
    check("la lectura repite su operacion", resp_op == OP_READ);

    //------------------------------------------------------------------
    // 4. La configuración se enmascara a dieciséis bits, y se dice
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_CONFIG, 32'hDEADBEEF);
    wait_apply;
    check("solo los dieciseis bits bajos llegan al control",
          control_config == 16'hBEEF);
    check("la respuesta informa el valor enmascarado",
          resp_value == 32'h0000BEEF);

    // El byte alto es tan real como el bajo. Los bits 8-15 no los lee todavía
    // ningún controlador, pero el registro los guarda y los devuelve: es la
    // diferencia entre un bit libre y un bit que no existe.
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000100);
    wait_apply;
    check("un bit del byte alto se guarda", control_config == 16'h0100);
    check("y vuelve en la respuesta", resp_value == 32'h00000100);

    // Se deja en algo conocido para el resto de la prueba.
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000002);
    wait_apply;
    check("control_config se puede volver a escribir", control_config == 16'h0002);

    //------------------------------------------------------------------
    // 5. Telemetría: marcha, selección y divisor
    //------------------------------------------------------------------
    // La selección se escribe primero y la marcha después, que es el orden
    // que usa la interfaz: con la telemetría corriendo la selección se
    // rechaza, y por buenas razones (ver más abajo).
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00001FFF);
    wait_apply;
    check("la seleccion completa se aplica", telem_sel == 13'h1FFF);
    check("la seleccion contesta OK", resp_status == ST_OK);
    check("la respuesta trae la seleccion escrita", resp_value == 32'h00001FFF);

    // Trece bits y nada más: lo que sobra se enmascara y se contesta
    // enmascarado, para que una seleccion que no cabe vuelva visiblemente
    // cambiada en vez de recortada en silencio.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'hFFFFFFFF);
    wait_apply;
    check("la seleccion se enmascara a trece bits", telem_sel == 13'h1FFF);
    check("y se contesta enmascarada", resp_value == 32'h00001FFF);

    // El divisor sale de la selección, no del anfitrión.
    send_frame(OP_READ, REG_TELEM_DIV, 32'h00000000);
    check("las trece senales dan divisor 194", resp_value == 32'd194);

    send_frame(OP_WRITE, REG_TELEM_DIV, 32'd50);
    check("el divisor no se puede escribir", resp_status == ST_READ_ONLY);
    check("y sigue siendo el que dicta la seleccion", resp_value == 32'd194);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    check("la telemetria arranca", resp_status == ST_OK);
    wait_apply;
    check("la marcha llega al dominio del lazo", telem_run == 1'b1);

    // Con la telemetría corriendo la selección queda congelada: cambiarla a
    // mitad de camino le daría al anfitrión filas de dos largos distintos sin
    // ninguna forma de notarlo. Hay que parar primero.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000001);
    check("la seleccion se rechaza en marcha", resp_status == ST_BUSY);
    check("y no cambia nada", telem_sel == 13'h1FFF);
    check("la respuesta trae la seleccion vigente", resp_value == 32'h00001FFF);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000002);
    check("un valor mayor que 1 se rechaza", resp_status == ST_RANGE);
    check("la respuesta trae la marcha que quedo", resp_value == 32'h00000001);

    send_frame(OP_READ, REG_STREAM, 32'h00000000);
    check("la marcha se puede leer", resp_value == 32'h00000001);

    // Parada, la selección se vuelve a poder escribir.
    send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    wait_apply;
    check("la telemetria para", telem_run == 1'b0);
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000104);
    wait_apply;
    check("parada, la seleccion se vuelve a escribir", telem_sel == 13'h104);
    send_frame(OP_READ, REG_TELEM_DIV, 32'h00000000);
    check("dos senales del ADC dan divisor 28", resp_value == 32'd28);

    // El contador de filas perdidas cruza desde el dominio del lazo.
    telem_drops = 16'd7;
    repeat (600) @(posedge clk_loop);   // el muestreo del cruce es de 1 ms
    send_frame(OP_READ, REG_TELEM_DRP, 32'h00000000);
    check("las filas perdidas se pueden leer", resp_value == 32'd7);
    send_frame(OP_WRITE, REG_TELEM_DRP, 32'd0);
    check("las filas perdidas no se escriben", resp_status == ST_READ_ONLY);

    // Se deja la selección completa puesta para las pruebas que siguen.
    send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00001FFF);
    wait_apply;

    //------------------------------------------------------------------
    // 6. Referencias
    //------------------------------------------------------------------
    send_frame(OP_WRITE, REG_I_SC_REF, 32'h12345678);
    wait_apply;
    check("i_sc_ref se aplica", i_sc_ref == 32'h12345678);
    check("la respuesta trae la referencia escrita", resp_value == 32'h12345678);

    send_frame(OP_READ, REG_I_SC_REF, 32'h00000000);
    check("i_sc_ref se puede leer", resp_value == 32'h12345678);

    send_frame(OP_WRITE, REG_I_BAT_REF, 32'hFFFFFF00);
    wait_apply;
    check("i_bat_ref acepta un valor negativo", i_bat_ref == 32'hFFFFFF00);

    send_frame(OP_WRITE, REG_V_SC_REF, 32'h00C00000);
    wait_apply;
    check("v_sc_ref se aplica", v_sc_ref == 32'h00C00000);

    //------------------------------------------------------------------
    // 7. Rampa de la referencia del bus
    //------------------------------------------------------------------
    // Sigue siendo el limitador de pendiente de esta referencia y de ninguna
    // otra: la reescritura del protocolo no debía tocarla.
    // El paso de la rampa es 0.001 en Q12.20, es decir ~1049 por ciclo del
    // lazo. Se usa un objetivo chico (0x00080000, medio volt) para que la
    // rampa termine en unos 500 ciclos en vez de 10.000: lo que se comprueba
    // es que no salta y que llega, y eso no depende de la distancia.
    send_frame(OP_WRITE, REG_V_BUS_REF, 32'h00080000);
    check("la lectura del bus devuelve el objetivo, no la rampa",
          resp_value == 32'h00080000);
    repeat (5) @(posedge clk_loop);
    check("v_bus_ref no salta de inmediato", v_bus_ref < 32'h00080000);
    repeat (250) @(posedge clk_loop);
    check("v_bus_ref esta a medio camino",
          v_bus_ref > 32'h00020000 && v_bus_ref < 32'h00070000);
    repeat (400) @(posedge clk_loop);
    check("v_bus_ref llego al objetivo", v_bus_ref == 32'h00080000);

    //------------------------------------------------------------------
    // 8. Direcciones retiradas
    //------------------------------------------------------------------
    // Tres registros de identificación existieron y ya no: la versión de
    // protocolo (0x70), las capacidades (0x72) y el identificador de
    // compilación (0x71). El 0x70 se reutilizó para el estado y se prueba más
    // abajo; los otros dos tienen que rechazarse como cualquier dirección
    // desconocida, y no contestar algo por inercia.
    //
    // El de compilación se sacó porque era un número puesto a mano que nadie
    // mantenía al día, y un número viejo miente peor de lo que informa una
    // dirección que no existe.
    send_frame(OP_READ, 8'h71, 32'h00000000);
    check("el identificador de compilacion ya no es una direccion",
          resp_status == ST_BAD_ADDR);

    send_frame(OP_READ, 8'h72, 32'h00000000);
    check("las capacidades ya no son una direccion",
          resp_status == ST_BAD_ADDR);

    //------------------------------------------------------------------
    // 9. Ganancias del Super-Twisting
    //------------------------------------------------------------------
    // Eran parámetros de control_subsystem, o sea que mover un número costaba
    // una compilación. Lo que se comprueba acá es que ahora se puedan escribir,
    // que arranquen en el juego sin desacoplamiento, y que una ganancia
    // negativa se rechace: en el Super-Twisting las dos son positivas por
    // construcción, y con el signo cambiado el control empuja para el lado
    // contrario del deslizamiento.
    check("lambda del convertidor 1 arranca en 0.1", lambda_sc == LAMBDA_RST);
    check("alpha del convertidor 1 arranca en 100",  alpha_sc  == ALPHA_RST );
    check("lambda del convertidor 2 arranca en 0.1", lambda_bat == LAMBDA_RST);
    check("alpha del convertidor 2 arranca en 100",  alpha_bat  == ALPHA_RST );

    // Los cuatro valores del juego con desacoplamiento, uno por registro, para
    // comprobar de paso que no hay dos direcciones cableadas al mismo destino.
    send_frame(OP_WRITE, REG_LAMBDA_SC, 32'h0001FA4);
    check("se acepta lambda del convertidor 1", resp_status == ST_OK);
    send_frame(OP_WRITE, REG_ALPHA_SC, 32'h00278D0);
    send_frame(OP_WRITE, REG_LAMBDA_BT, 32'h0000A60);
    send_frame(OP_WRITE, REG_ALPHA_BT, 32'h00067C2);
    wait_apply;

    check("lambda del convertidor 1 llego al control", lambda_sc  == 32'h0001FA4);
    check("alpha del convertidor 1 llego al control",  alpha_sc   == 32'h00278D0);
    check("lambda del convertidor 2 llego al control", lambda_bat == 32'h0000A60);
    check("alpha del convertidor 2 llego al control",  alpha_bat  == 32'h00067C2);

    send_frame(OP_READ, REG_ALPHA_SC, 32'h00000000);
    check("una ganancia se lee de vuelta", resp_value == 32'h00278D0);

    // Negativa: se rechaza y se contesta lo que quedó, no lo que se pidió.
    send_frame(OP_WRITE, REG_LAMBDA_SC, 32'hFFFFF800);
    check("una ganancia negativa se rechaza", resp_status == ST_RANGE);
    check("y la respuesta trae la que sigue vigente",
          resp_value == 32'h0001FA4);
    wait_apply;
    check("una ganancia negativa no llega al control", lambda_sc == 32'h0001FA4);

    //------------------------------------------------------------------
    // 10. Ganancias en uso
    //------------------------------------------------------------------
    // El 0x20 es lo que se pidio; el 0x24 es lo que esta pasando. Con la ley
    // adaptiva apagada dan lo mismo, y con la ley encendida el 0x20 queda
    // guardado sin efecto mientras el 0x24 sigue a la ley. Aca se comprueba
    // que sean dos cosas separadas de verdad: se mueve el valor del lazo sin
    // tocar ningun registro, y solo el 0x24 lo refleja.
    // Valores deliberadamente distintos de los que quedaron en el 0x20-0x23:
    // si las dos direcciones estuvieran cableadas al mismo registro, con
    // valores iguales la prueba pasaria igual y no diria nada.
    lam_sc_live = 32'h00111111;
    alp_sc_live = 32'h00222222;
    lam_bt_live = 32'h00333333;
    alp_bt_live = 32'h00444444;
    // El aviso del monitor cruza cada 256 ciclos del lazo, mas los dos
    // flip-flops del otro lado.
    repeat (300) @(posedge clk_loop);

    send_frame(OP_READ, 8'h24, 32'h00000000);
    check("hay registro de lambda en uso del convertidor 1",
          resp_status == ST_OK);
    check("y trae lo que el lazo esta usando", resp_value == 32'h00111111);

    send_frame(OP_READ, 8'h25, 32'h00000000);
    check("alpha en uso del convertidor 1", resp_value == 32'h00222222);
    send_frame(OP_READ, 8'h26, 32'h00000000);
    check("lambda en uso del convertidor 2", resp_value == 32'h00333333);
    send_frame(OP_READ, 8'h27, 32'h00000000);
    check("alpha en uso del convertidor 2", resp_value == 32'h00444444);

    // La consigna no se movio: son dos cosas distintas, no dos nombres de la
    // misma. El 0x20 quedo en 0x0001FA4 de la seccion anterior.
    send_frame(OP_READ, REG_LAMBDA_SC, 32'h00000000);
    check("la consigna del 0x20 siguio donde estaba",
          resp_value == 32'h0001FA4);

    // Y no se puede escribir lo que el control esta usando.
    send_frame(OP_WRITE, 8'h24, 32'h00000001);
    check("las ganancias en uso son de solo lectura",
          resp_status == ST_READ_ONLY);
    check("y la escritura no cambia lo que reportan",
          resp_value == 32'h00111111);

    // Y siguen al lazo cuando el lazo se mueve, que es para lo que existen.
    lam_sc_live = 32'h00555555;
    repeat (300) @(posedge clk_loop);
    send_frame(OP_READ, 8'h24, 32'h00000000);
    check("siguen al lazo cuando la ganancia cambia sola",
          resp_value == 32'h00555555);

    //------------------------------------------------------------------
    // 11. Registro de estado
    //------------------------------------------------------------------
    // Refleja las llaves del PWM. La interfaz lo usa para no dejar cambiar de
    // superficie con los convertidores conmutando. Entre cambiar la llave y
    // leerla hay que darle tiempo a los dos flip-flops del sincronizador; el
    // viaje de la trama ya son miles de ciclos, así que alcanza de sobra.
    pwm_enable = 2'b00;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("hay registro de estado", resp_status == ST_OK);
    check("con las dos llaves abajo el estado es cero", resp_value == 32'h00000000);

    pwm_enable = 2'b01;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("la llave del convertidor 1 aparece en el bit 0",
          resp_value == 32'h00000001);

    pwm_enable = 2'b10;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("la llave del convertidor 2 aparece en el bit 1",
          resp_value == 32'h00000002);

    pwm_enable = 2'b11;
    send_frame(OP_READ, REG_STATUS, 32'h00000000);
    check("las dos llaves arriba dan los dos bits", resp_value == 32'h00000003);
    check("y el resto de la palabra queda en cero", resp_value[31:2] == 30'b0);

    // Es de sólo lectura: la placa no deja que la interfaz invente el estado
    // de una llave física.
    send_frame(OP_WRITE, REG_STATUS, 32'h00000000);
    check("el estado no se puede escribir", resp_status == ST_READ_ONLY);
    check("y la escritura no cambia lo que reporta", resp_value == 32'h00000003);

    pwm_enable = 2'b00;

    //------------------------------------------------------------------
    // 12. Rechazos
    //------------------------------------------------------------------
    send_frame(OP_WRITE, 8'h55, 32'h000000FF);
    check("una direccion desconocida se rechaza", resp_status == ST_BAD_ADDR);
    check("y no toca el registro 0", control_config == 16'h0002);

    send_frame(OP_READ, 8'h55, 32'h00000000);
    check("leer una direccion desconocida tambien se rechaza",
          resp_status == ST_BAD_ADDR);

    send_frame(8'h7F, REG_CONFIG, 32'h00000000);
    check("una operacion desconocida se rechaza", resp_status == ST_BAD_OP);
    check("y tampoco toca el registro 0", control_config == 16'h0002);

    //------------------------------------------------------------------
    // 13. CRC malo: no se aplica y no se contesta
    //------------------------------------------------------------------
    send_bad_frame(OP_WRITE, REG_CONFIG, 32'h000000FF);
    wait_apply;
    check("una trama con CRC malo no se aplica", control_config == 16'h0002);
    check("una trama con CRC malo no se contesta", captured_valid == 1'b0);

    // Y la siguiente trama buena sí, es decir la FSM no quedó trabada.
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000000A);
    wait_apply;
    check("la FSM se recupera de un CRC malo", control_config == 16'h000A);

    //------------------------------------------------------------------
    // 14. Ruido en la línea RX
    //------------------------------------------------------------------
    // El motivo de todo esto. Con el protocolo viejo cada uno de estos bytes
    // era una orden: 0x00 detenia la transmision, 0x07 la arrancaba, 0x0B
    // empezaba a escribir la referencia del bus con lo que viniera detras.
    captured_valid = 1'b0;   // la respuesta legitima anterior no cuenta
    send_byte(8'h00); send_byte(8'h07); send_byte(8'h0B); send_byte(8'h1F);
    send_byte(8'h04); send_byte(8'h0F); send_byte(8'h03); send_byte(8'hFF);
    wait_apply;
    check("el ruido no cambia la seleccion", telem_sel == 13'h1FFF);
    check("el ruido no cambia la configuracion", control_config == 16'h000A);
    check("el ruido no cambia las referencias", i_sc_ref == 32'h12345678);
    check("el ruido no genera respuestas", captured_valid == 1'b0);

    // Un sincronismo suelto seguido de basura tampoco.
    captured_valid = 1'b0;
    send_byte(SYNC); send_byte(8'h01); send_byte(8'h00);
    send_byte(8'h00); send_byte(8'h00); send_byte(8'h00);
    send_byte(8'hFF); send_byte(8'h00); send_byte(8'h00);
    wait_apply;
    check("un sincronismo con CRC inventado no se aplica",
          control_config == 16'h000A);
    check("un sincronismo con CRC inventado no se contesta",
          captured_valid == 1'b0);

    // Y después de todo eso una trama legítima sigue funcionando.
    send_frame(OP_WRITE, REG_CONFIG, 32'h0000000C);
    wait_apply;
    check("una trama valida despues del ruido se aplica",
          control_config == 16'h000C);

    //------------------------------------------------------------------
    // 15. Trama truncada
    //------------------------------------------------------------------
    // Se cortan seis bytes y se deja correr el timeout de 100 ms.
    captured_valid = 1'b0;
    send_byte(SYNC); send_byte(OP_WRITE); send_byte(REG_CONFIG);
    send_byte(8'h00); send_byte(8'h00); send_byte(8'h00);
    repeat (6000) @(posedge clk_50);   // 120 us: no alcanza el timeout
    check("una trama a medias no se aplica todavia", control_config == 16'h000C);
    #101_000_000;                      // 101 ms: ahora si
    send_frame(OP_WRITE, REG_CONFIG, 32'h00000011);
    wait_apply;
    check("la FSM se recupera de una trama truncada",
          control_config == 16'h0011);

    //------------------------------------------------------------------
    // 16. Reset
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (4) @(posedge clk_loop);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);
    check("control_config se limpia con el reset", control_config == 16'h0000);
    check("la telemetria se para con el reset", telem_run == 1'b0);

    send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    wait_apply;
    check("la FSM sigue viva despues del reset", telem_run == 1'b1);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" RX DECODER: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FALLIDOS ***", fail_count);
    else $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
