//======================================================================
//
// @file       tb_communication_subsystem.v
// @brief      Testbench de integración completa para el subsistema de comunicaciones.
//
// @author     bengubkien
// @date       2026-08-26
//
//======================================================================

//======================================================================
// @module    tb_communication_subsystem
// @brief     Verifica el lazo completo: trama por UART -> decodificador ->
//            banco de registros -> empaquetador -> UART de vuelta.
//
// @details
// Este es el único testbench donde los bytes recorren el camino entero, por
// dos UART reales y sin atajos. Valida:
//
// 1. Que una trama de comando de nueve bytes se reciba, se verifique y se
//    aplique.
// 2. Que la respuesta salga por el cable como un paquete KLV de clave 4, con
//    su propio CRC, y que el CRC que llega sea el que corresponde.
// 3. Que la telemetría siga funcionando igual que antes, y que el modo lo
//    seleccione ahora una escritura al registro 0x01.
// 4. Que la respuesta tenga prioridad sobre la telemetría y no la interrumpa.
// 5. Que el ruido en la línea RX no sea un comando. Con el protocolo anterior
//    cada byte por debajo de 0x10 lo era.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_communication_subsystem ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;    // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000;  // 5 us

  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;
  localparam [7:0] ST_BAD_ADDR  = 8'h01;
  localparam [7:0] ST_READ_ONLY = 8'h02;

  localparam [7:0] REG_CONFIG   = 8'h00;
  localparam [7:0] REG_STREAM   = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_I_SC_REF = 8'h10;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_STATUS   = 8'h70;

  //--------------------------------------------------------------------
  // Señales
  //--------------------------------------------------------------------
  reg clk;
  reg clk_loop;
  reg reset_n;
  wire [15:0] control_config;

  // Entradas
  reg        pc_tx_dv;
  reg  [7:0] pc_tx_byte;

  // Llaves del PWM. En la placa son físicas; acá son un registro que el
  // testbench mueve para ver si el estado llega hasta el cable.
  reg  [1:0] pwm_enable = 2'b00;

  // Ganancias que el lazo tendria en uso. El banco las mueve a mano para
  // ver si llegan hasta el cable por el 0x24-0x27.
  // Las ganancias de encendido del RTL (GAIN_LAMBDA_RST / GAIN_ALPHA_RST de
  // uart_rx_decoder.v). Estaban en 0.5 y 10, de antes del arreglo del
  // integrador del Super-Twisting, y por eso fallaban dos comprobaciones.
  reg [31:0] lam_sc_live = 32'h0000019A;
  reg [31:0] alp_sc_live = 32'h00064000;
  reg [31:0] lam_bt_live = 32'h0000019A;
  reg [31:0] alp_bt_live = 32'h00064000;

  // Variables internas del control, con valores fijos y reconocibles.
  reg signed [31:0] s_1_live = 32'h11112222;
  reg signed [31:0] s_2_live = 32'h33334444;
  reg        [11:0] d_1      = 12'h123;
  reg        [11:0] d_2      = 12'h456;

  wire signed [31:0] lambda_sc ;
  wire signed [31:0] alpha_sc  ;
  wire signed [31:0] lambda_bat;
  wire signed [31:0] alpha_bat ;
  wire       pc_to_fpga_serial;

  // Salidas
  wire       fpga_to_pc_serial;
  wire       pc_rx_dv;
  wire [7:0] pc_rx_byte;
  wire       pc_tx_active;

  // Salidas del DUT
  wire [31:0] i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref;

  // Bytes recogidos de una respuesta
  reg [7:0] got [0:11];
  integer   k;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[APROBADO] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FALLIDO] %0s", name);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // CRC-16/MODBUS, calculado por el testbench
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
    input [ 7:0] op;
    input [ 7:0] addr;
    input [31:0] value;
    reg   [15:0] c;
    begin
      c = 16'hFFFF;
      c = crc_step(c, SYNC);
      c = crc_step(c, op  );
      c = crc_step(c, addr);
      c = crc_step(c, value[31:24]);
      c = crc_step(c, value[23:16]);
      c = crc_step(c, value[15: 8]);
      c = crc_step(c, value[ 7: 0]);
      frame_crc = c;
    end
  endfunction

  //--------------------------------------------------------------------
  // "PC": envío y recepción de bytes
  //--------------------------------------------------------------------
  // El estímulo cambia en el flanco de bajada. Puesto en el de subida, la
  // baja de pc_tx_dv cae en el mismo paso de simulación en que el transmisor
  // lo muestrea, y qué ve depende del orden en que el simulador atienda los
  // dos bloques: en Questa salía el byte y en Icarus no salía ninguno.
  task pc_send_byte;
    input [7:0] b;
    begin
      // El transmisor sólo mira data_valid estando en reposo. Si todavía está
      // sacando el byte anterior, este se descarta sin aviso y la trama llega
      // corta -- que es exactamente lo que el decodificador está preparado
      // para descartar, así que el síntoma es un silencio, no un error.
      while (pc_tx_active) @(posedge clk);
      @(negedge clk);
      pc_tx_byte = b;
      pc_tx_dv   = 1'b1;
      @(negedge clk);
      pc_tx_dv   = 1'b0;
      // Y se espera a que el byte entero llegue al decodificador antes de
      // empezar el siguiente. Un flanco, no un nivel: con `wait` sobre el
      // nivel, un data_valid todavía en alto del byte anterior lo daría por
      // recibido de inmediato.
      @(posedge DUT.UART_RX_INST.data_valid);
      @(posedge clk);
    end
  endtask

  task pc_send_frame;
    input [ 7:0] op;
    input [ 7:0] addr;
    input [31:0] value;
    reg   [15:0] c;
    begin
      c = frame_crc(op, addr, value);
      pc_send_byte(SYNC        );
      pc_send_byte(op          );
      pc_send_byte(addr        );
      pc_send_byte(value[31:24]);
      pc_send_byte(value[23:16]);
      pc_send_byte(value[15: 8]);
      pc_send_byte(value[ 7: 0]);
      pc_send_byte(c[ 7:0]     );  // byte bajo primero, como en Modbus
      pc_send_byte(c[15:8]     );
    end
  endtask

  // uart_rx deja received_byte válido justo después de que cae data_valid.
  task pc_get_byte;
    output [7:0] b;
    begin
      @(posedge pc_rx_dv);
      @(negedge pc_rx_dv);
      @(posedge clk);
      b = pc_rx_byte;
    end
  endtask

  // Recoge los doce bytes de un paquete de respuesta y los deja en `got`.
  // Sólo sirve con la telemetría detenida, cuando la respuesta es lo único
  // que sale del DUT.
  task pc_get_response;
    integer j;
    begin
      for (j = 0; j < 12; j = j + 1) pc_get_byte(got[j]);
    end
  endtask

  // Con la telemetría corriendo, descarta paquetes hasta encontrar la
  // respuesta, y la deja en `got`.
  //
  // La respuesta tiene prioridad, pero eso no quiere decir que salga primero.
  // El empaquetador lee `command_case` un ciclo más tarde de lo que lo
  // escribe, así que entre que el pedido cruza de dominio y que la respuesta
  // sale caben uno o dos paquetes de telemetría. Es la estructura que el
  // módulo ya tenía y la lectura de referencias vieja tenía el mismo retardo;
  // a 7.700 paquetes por segundo son unos 130 us.
  //
  // tele_len -- bytes de un paquete de telemetría, cabecera incluida.
  // Busca la respuesta del banco de registros entre los paquetes de
  // telemetría. El largo de cada paquete que se saltea sale de su propio
  // nibble de longitud y no de un parámetro: los paquetes de una fila ya no
  // miden todos lo mismo, así que suponerles un largo fijo desalinearía el
  // lector en cuanto la selección tenga señales de anchos distintos. Es la
  // misma regla que aplica el anfitrión.
  task pc_find_response;
    integer guard;
    integer j;
    reg [7:0] trash;
    begin
      guard  = 0;
      got[1] = 8'h00;
      while (got[1] != 8'h4A && guard < 60) begin
        pc_get_byte(got[0]);
        if (got[0] == 8'hFF) begin
          pc_get_byte(got[1]);
          if (got[1] == 8'h4A) begin
            for (j = 2; j < 12; j = j + 1) pc_get_byte(got[j]);
          end else begin
            // Telemetría: se consume entera para no perder el alineamiento.
            for (j = 0; j < (got[1] & 8'h0F); j = j + 1) pc_get_byte(trash);
            guard = guard + 1;
          end
        end else guard = guard + 1;
      end
    end
  endtask

  // Comprueba el paquete que quedó en `got` contra lo esperado.
  // Se posiciona en el arranque de un paquete con la clave/longitud buscada,
  // salteando paquetes enteros segun su propio nibble de longitud. Es la
  // resincronización que hace el anfitrión: la clave 0 es el ancla de una
  // fila, y lo que no sea esa clave se descarta entero.
  task pc_wait_key;
    input [7:0] want;
    integer guard;
    integer j;
    reg [7:0] trash;
    begin
      guard  = 0;
      got[1] = 8'h00;
      while (got[1] != want && guard < 60) begin
        pc_get_byte(got[0]);
        if (got[0] == 8'hFF) begin
          pc_get_byte(got[1]);
          if (got[1] != want) begin
            for (j = 0; j < (got[1] & 8'h0F); j = j + 1) pc_get_byte(trash);
            guard = guard + 1;
          end
        end else guard = guard + 1;
      end
    end
  endtask

  task check_response;
    input [511:0] name;
    input [  7:0] op;
    input [  7:0] status;
    input [  7:0] addr;
    input [ 31:0] value;
    reg   [ 15:0] expected;
    reg   [ 15:0] arrived;
    begin
      expected = 16'hFFFF;
      expected = crc_step(expected, 8'hFF  );
      expected = crc_step(expected, 8'h4A  );
      expected = crc_step(expected, op     );
      expected = crc_step(expected, status );
      expected = crc_step(expected, 8'h00  );
      expected = crc_step(expected, addr   );
      expected = crc_step(expected, value[31:24]);
      expected = crc_step(expected, value[23:16]);
      expected = crc_step(expected, value[15: 8]);
      expected = crc_step(expected, value[ 7: 0]);
      arrived  = {got[11], got[10]};   // llega el byte bajo primero

      check(name, got[0] == 8'hFF && got[1] == 8'h4A &&
                  got[2] == op && got[3] == status &&
                  got[4] == 8'h00 && got[5] == addr &&
                  got[6] == value[31:24] && got[7] == value[23:16] &&
                  got[8] == value[15:8] && got[9] == value[7:0] &&
                  arrived == expected);
      if (got[0] !== 8'hFF || arrived !== expected)
        $display("        recibido: %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h %02h",
                 got[0], got[1], got[2], got[3], got[4], got[5],
                 got[6], got[7], got[8], got[9], got[10], got[11]);
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  communication_subsystem DUT (
    .clk              (clk),
    .loop_clk         (clk_loop),
    .enable           (reset_n),
    .control_config   (control_config),
    .uart_rx_pin      (pc_to_fpga_serial),
    .uart_tx_pin      (fpga_to_pc_serial),
    // Datos de prueba estáticos para telemetría
    .adc_channel_1    (12'hAAA), // i_sc
    .adc_channel_2    (12'hBBB), // v_bus
    .adc_channel_3    (12'hCCC), // i_bat
    .adc_channel_4    (12'hDDD), // v_sc
    .adc_channel_5    (12'hEEE), // v_bat
    // Variables internas del control, para la telemetria seleccionable
    .s_1_live         (s_1_live),
    .s_2_live         (s_2_live),
    .d_1              (d_1),
    .d_2              (d_2),
    // Llaves del PWM, para el registro de estado
    .pwm_enable       (pwm_enable),
    // Salidas de referencia
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref),
    // Ganancias del Super-Twisting
    .lambda_sc_live   (lam_sc_live),
    .alpha_sc_live    (alp_sc_live),
    .lambda_bat_live  (lam_bt_live),
    .alpha_bat_live   (alp_bt_live),
    .lambda_sc        (lambda_sc),
    .alpha_sc         (alpha_sc),
    .lambda_bat       (lambda_bat),
    .alpha_bat        (alpha_bat)
  );

  //--------------------------------------------------------------------
  // Módulos "PC" simulados (la tasa de baudios debe coincidir con la del DUT)
  //--------------------------------------------------------------------
  localparam BAUD_CLKS = 54;

  uart_tx #(.CLKS_PER_BIT(BAUD_CLKS)) TX_PC (
    .clk          (clk),
    .data_valid   (pc_tx_dv),
    .byte_to_send (pc_tx_byte),
    .tx_active    (pc_tx_active),
    .serial_data  (pc_to_fpga_serial),
    .tx_done      ()
  );

  uart_rx #(.CLKS_PER_BIT(BAUD_CLKS)) RX_PC (
    .clk           (clk),
    .serial_data   (fpga_to_pc_serial),
    .data_valid    (pc_rx_dv),
    .received_byte (pc_rx_byte)
  );

  //--------------------------------------------------------------------
  // Generación de reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD/2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Perro guardián
  //--------------------------------------------------------------------
  // Casi todas las esperas de este testbench son por un byte que tiene que
  // salir del DUT. Si no sale, la simulación se queda colgada sin decir por
  // qué; esto la corta e imprime el estado interno, que es lo que hace falta
  // para saber dónde se trabó.
  initial begin
    #20_000_000;  // 20 ms, mil veces lo que tarda la prueba más larga
    $display("*** PERRO GUARDIAN: la simulacion no avanzo ***");
    $display("    decodificador: estado=%0d  byte=%0d  crc_rx=%04h  crc_trama=%04h",
             DUT.RX_DECODER_INST.state, DUT.RX_DECODER_INST.byte_idx,
             DUT.RX_DECODER_INST.rx_crc, DUT.RX_DECODER_INST.frame_crc);
    $display("    respuesta: req=%b ack=%b status=%02h valor=%08h",
             DUT.resp_req, DUT.resp_ack,
             DUT.RX_DECODER_INST.resp_status, DUT.RX_DECODER_INST.resp_value);
    $display("    empaquetador: caso=%02h len=%0d disparo=%b",
             DUT.KLV_PACKER_INST.command_case, DUT.KLV_PACKER_INST.klv_packet_len_r,
             DUT.KLV_PACKER_INST.send_trigger);
    $display("    transmisor: estado=%0d indice=%0d listo=%b",
             DUT.KLV_TX_INST.state, DUT.KLV_TX_INST.byte_index,
             DUT.KLV_TX_INST.packet_tx_done);
    $display("    control_config=%04h  telem_run=%b  telem_sel=%04h  div=%0d",
             control_config, DUT.telem_run, DUT.telem_sel,
             DUT.TELEMETRY_SEQ_INST.div);
    $display(" Subsistema de comunicaciones: %0d/%0d APROBADOS (INCOMPLETO)",
             pass_count, total_tests);
    $finish;
  end

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 3.3: Subsistema de comunicaciones");
    $display("========================================");

    reset_n = 1'b0;
    pc_tx_dv = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_loop);

    //------------------------------------------------------------------
    // 1. Escritura de configuración, con la respuesta por el cable
    //------------------------------------------------------------------
    // Con el modo de transmisión en 0 no hay telemetría, así que lo único que
    // sale del DUT es la respuesta.
    $display("  Escribiendo la configuracion del control...");
    pc_send_frame(OP_WRITE, REG_CONFIG, 32'h0000008E);
    pc_get_response;
    check_response("respuesta a la escritura de configuracion",
                   OP_WRITE, ST_OK, REG_CONFIG, 32'h0000008E);
    repeat (4) @(posedge clk_loop);
    check("control_config llego al bus del control", control_config == 16'h008E);

    //------------------------------------------------------------------
    // 2. Lectura de vuelta
    //------------------------------------------------------------------
    pc_send_frame(OP_READ, REG_CONFIG, 32'h00000000);
    pc_get_response;
    check_response("respuesta a la lectura de configuracion",
                   OP_READ, ST_OK, REG_CONFIG, 32'h0000008E);

    //------------------------------------------------------------------
    // 3. Referencia: escritura y lectura
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, REG_I_SC_REF, 32'h01800000);
    pc_get_response;
    check_response("respuesta a la escritura de i_sc_ref",
                   OP_WRITE, ST_OK, REG_I_SC_REF, 32'h01800000);
    repeat (4) @(posedge clk_loop);
    check("i_sc_ref llego al lazo de control", i_sc_ref == 32'h01800000);

    pc_send_frame(OP_READ, REG_I_SC_REF, 32'h00000000);
    pc_get_response;
    check_response("respuesta a la lectura de i_sc_ref",
                   OP_READ, ST_OK, REG_I_SC_REF, 32'h01800000);

    //------------------------------------------------------------------
    // 4. Ganancia: escritura y llegada al lazo
    //------------------------------------------------------------------
    // Cruza su propio aviso de dominio, aparte del de las referencias, así que
    // vale la pena verlo llegar por el camino entero y no sólo en el banco del
    // decodificador.
    check("lambda del convertidor 1 arranca en 0.1", lambda_sc == 32'h0000019A);

    pc_send_frame(OP_WRITE, REG_LAMBDA_SC, 32'h0001FA4);
    pc_get_response;
    check_response("respuesta a la escritura de lambda",
                   OP_WRITE, ST_OK, REG_LAMBDA_SC, 32'h0001FA4);
    repeat (8) @(posedge clk_loop);
    check("lambda llego al lazo de control", lambda_sc == 32'h0001FA4);
    check("y no movio las otras tres", alpha_sc == 32'h00064000 &&
          lambda_bat == 32'h0000019A && alpha_bat == 32'h00064000);

    //------------------------------------------------------------------
    // 5. Ganancia en uso: del lazo hasta el cable
    //------------------------------------------------------------------
    // Cruza al reves que las referencias — del dominio del lazo al de clk_50 —
    // con su propio aviso, asi que vale la pena verlo llegar por el camino
    // entero y no solo en el banco del decodificador.
    lam_sc_live = 32'h00ABCDEF;
    repeat (300) @(posedge clk_loop);

    pc_send_frame(OP_READ, 8'h24, 32'h00000000);
    pc_get_response;
    check_response("la ganancia en uso llega hasta el cable",
                   OP_READ, ST_OK, 8'h24, 32'h00ABCDEF);

    pc_send_frame(OP_WRITE, 8'h24, 32'h00000000);
    pc_get_response;
    check_response("y es de solo lectura",
                   OP_WRITE, ST_READ_ONLY, 8'h24, 32'h00ABCDEF);

    //------------------------------------------------------------------
    // 6. Registro de estado
    //------------------------------------------------------------------
    // Acá se prueba el camino entero, no el decodificador solo: la llave entra
    // por un pin del nivel superior, cruza al dominio de clk_50, y tiene que
    // salir por el cable dentro de un paquete KLV con su CRC. El testbench del
    // decodificador ya comprueba la lógica; lo que puede fallar acá es el
    // cableado entre módulos, que es lo que se agregó.
    pwm_enable = 2'b00;
    pc_send_frame(OP_READ, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("con las llaves abajo el estado es cero",
                   OP_READ, ST_OK, REG_STATUS, 32'h00000000);

    pwm_enable = 2'b10;
    pc_send_frame(OP_READ, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("la llave del convertidor 2 llega hasta el cable",
                   OP_READ, ST_OK, REG_STATUS, 32'h00000002);

    pwm_enable = 2'b11;
    pc_send_frame(OP_WRITE, REG_STATUS, 32'h00000000);
    pc_get_response;
    check_response("el estado es de solo lectura y contesta lo que tiene",
                   OP_WRITE, ST_READ_ONLY, REG_STATUS, 32'h00000003);

    pwm_enable = 2'b00;

    //------------------------------------------------------------------
    // 7. Una direccion inexistente se rechaza, no se ignora
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, 8'h55, 32'h000000FF);
    pc_get_response;
    check_response("respuesta a una direccion inexistente",
                   OP_WRITE, ST_BAD_ADDR, 8'h55, 32'h00000000);
    repeat (4) @(posedge clk_loop);
    check("una direccion inexistente no toca la configuracion",
          control_config == 16'h008E);

    //------------------------------------------------------------------
    // 8. Ruido en la línea RX
    //------------------------------------------------------------------
    // El motivo de todo el protocolo. Cada uno de estos bytes era un comando:
    // 0x01 pedia i_sc, 0x00 detenia la transmision, 0x0B empezaba a escribir
    // la referencia del bus con lo que viniera detras.
    $display("  Inyectando ruido en la linea RX...");
    pc_send_byte(8'h01); pc_send_byte(8'h00); pc_send_byte(8'h0B);
    pc_send_byte(8'h07); pc_send_byte(8'h1F); pc_send_byte(8'h04);
    pc_send_byte(8'h0F); pc_send_byte(8'h03);
    repeat (8) @(posedge clk_loop);
    check("el ruido no cambio la configuracion", control_config == 16'h008E);
    check("el ruido no cambio la referencia", i_sc_ref == 32'h01800000);
    check("el ruido no arranco la telemetria", pc_rx_dv == 1'b0);

    //------------------------------------------------------------------
    // 9. Telemetría: una señal sola
    //------------------------------------------------------------------
    // Dos escrituras: qué se quiere (0x02) y arrancar (0x01). El orden importa
    // — con la telemetría corriendo la selección se rechaza — y es el que usa
    // la interfaz.
    $display("  Arrancando la telemetria de i_sc sola...");
    pc_send_frame(OP_WRITE, REG_TELEM_SEL, 32'd4);   // indice canonico 2
    pc_find_response;
    check_response("respuesta a la seleccion",
                   OP_WRITE, ST_OK, REG_TELEM_SEL, 32'd4);

    pc_send_frame(OP_READ, REG_TELEM_DIV, 32'd0);
    pc_find_response;
    check_response("el divisor de una senal es 20",
                   OP_READ, ST_OK, REG_TELEM_DIV, 32'd20);

    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000001);

    // La marcha se aplica en cuanto la trama se verifica, y la respuesta tarda
    // un poco más en cruzar al otro dominio, así que la telemetría ya está
    // saliendo cuando aparece. Se busca entre los paquetes.
    pc_find_response;
    check_response("respuesta a la marcha",
                   OP_WRITE, ST_OK, REG_STREAM, 32'h00000001);

    // Una sola señal entra en un paquete: clave 12, dos bytes de valor. El ADC
    // es de 12 bits, así que el nibble alto de la muestra es cero. La
    // respuesta terminó en un límite de paquete, de modo que el siguiente byte
    // es una cabecera.
    for (k = 0; k < 4; k = k + 1) pc_get_byte(got[k]);
    check("telemetria: cabecera 0xFF", got[0] == 8'hFF);
    check("telemetria: clave 0, dos bytes (0x02)", got[1] == 8'h02);
    check("telemetria: muestra alta 0x0A", got[2] == 8'h0A);
    check("telemetria: muestra baja 0xAA", got[3] == 8'hAA);

    // Un segundo paquete, para ver que el flujo se sostiene solo.
    for (k = 0; k < 4; k = k + 1) pc_get_byte(got[k]);
    check("la telemetria sigue fluyendo",
          got[0] == 8'hFF && got[1] == 8'h02 &&
          got[2] == 8'h0A && got[3] == 8'hAA);

    //------------------------------------------------------------------
    // 9b. Una fila que no entra en un paquete
    //------------------------------------------------------------------
    // Cinco señales de anchos distintos, para ver una fila repartida en
    // paquetes con claves consecutivas. Indices canonicos: s_1 (0), s_2 (1),
    // i_sc (2), v_bus (8) y d_1 (11) -> mascara 0x907, siete palabras.
    //
    // El plan glotón las reparte así:
    //   paquete 0, clave 0: s_1 + s_2 + i_sc -> cinco palabras, 10 bytes
    //   paquete 1, clave 1: v_bus + d_1      -> dos palabras,    4 bytes
    //
    // Lo que se comprueba es que las dos superficies de 32 bits salen enteras
    // y que la fila sigue en el paquete siguiente con la clave que le toca.
    $display("  Una fila repartida en dos paquetes...");
    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    pc_find_response;
    check_response("la telemetria para antes de reconfigurar",
                   OP_WRITE, ST_OK, REG_STREAM, 32'd0);
    repeat (200) @(posedge clk_loop);
    pc_send_frame(OP_WRITE, REG_TELEM_SEL, 32'h00000907);
    pc_find_response;
    check_response("la seleccion mixta se acepta",
                   OP_WRITE, ST_OK, REG_TELEM_SEL, 32'h00000907);

    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000001);
    pc_find_response;

    // Se busca el arranque de una fila: la clave 0 es el ancla de
    // resincronización, igual que del lado del anfitrión.
    pc_wait_key(8'h0A);
    check("paquete 0 de la fila: clave 0, cinco palabras", got[1] == 8'h0A);
    for (k = 2; k < 12; k = k + 1) pc_get_byte(got[k]);
    check("paquete 0: s_1 entero, sin partir",
          got[2] == 8'h11 && got[3] == 8'h11 &&
          got[4] == 8'h22 && got[5] == 8'h22);
    check("paquete 0: s_2 entero, sin partir",
          got[6] == 8'h33 && got[7] == 8'h33 &&
          got[8] == 8'h44 && got[9] == 8'h44);
    check("paquete 0: i_sc cierra el paquete",
          got[10] == 8'h0A && got[11] == 8'hAA);

    for (k = 0; k < 6; k = k + 1) pc_get_byte(got[k]);
    check("paquete 1 de la fila: cabecera y clave 1, cuatro bytes",
          got[0] == 8'hFF && got[1] == 8'h14);
    check("paquete 1: v_bus y d_1",
          got[2] == 8'h0B && got[3] == 8'hBB &&
          got[4] == 8'h01 && got[5] == 8'h23);

    //------------------------------------------------------------------
    // 10. Una respuesta en medio de la telemetría
    //------------------------------------------------------------------
    // Se intercala entre dos paquetes, no dentro de uno: el empaquetador sólo
    // elige qué armar cuando el transmisor está libre.
    $display("  Preguntando con la telemetria corriendo...");
    pc_send_frame(OP_READ, REG_CONFIG, 32'h00000000);

    pc_find_response;
    check_response("respuesta entregada en medio de la telemetria",
                   OP_READ, ST_OK, REG_CONFIG, 32'h0000008E);

    //------------------------------------------------------------------
    // 11. Detener la telemetría
    //------------------------------------------------------------------
    pc_send_frame(OP_WRITE, REG_STREAM, 32'h00000000);
    repeat (200) @(posedge clk_loop);
    check("la telemetria se detiene", DUT.telem_run == 1'b0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Subsistema de comunicaciones: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
