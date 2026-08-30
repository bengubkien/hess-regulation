//======================================================================
//
// @file       tb_klv_transmitter.v
// @brief      Banco de pruebas de la integración klv_packer + klv_tx.
//
//======================================================================
//
// Valida la integración de los módulos klv_packer y klv_tx:
//
//   - un pedazo de fila de telemetría se arma, se acusa una sola vez y se
//     serializa byte a byte;
//   - la respuesta del banco de registros desplaza a la telemetría, sale
//     exactamente una vez y no vuelve a salir después de un hueco largo;
//   - un paquete que ya arrancó no se puede corromper desde afuera.
//
// El secuenciador no se instancia: su interfaz se emula con registros, que es
// lo que permite forzar acá los casos de borde (nada listo, dato cambiando a
// mitad de transmisión) que en el módulo real dependen del divisor.
//
//======================================================================

`timescale 1ns / 1ps

module tb_klv_transmitter;

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 20; // 50 MHz

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         clk;
  reg         reset_n;
  reg         telem_run;
  reg         pack_trigger;

  reg         resp_req;
  reg  [95:0] resp_packet;
  wire        resp_ack;

  // Interfaz emulada del secuenciador
  reg  [95:0] chunk_packet;
  reg  [ 7:0] chunk_len;
  reg         chunk_valid;
  wire        chunk_take;

  wire [95:0] klv_packet;
  wire [7:0]  klv_packet_len;
  wire        send_trigger;

  wire        packet_tx_done;
  wire        uart_data_valid;
  wire [7:0]  klv_tx_byte;

  // Emulación UART para el handshake de klv_tx
  reg uart_tx_active;
  reg uart_tx_done;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
  integer total_tests = 0;
  integer tx_guard = 0;
  integer take_count = 0;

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

  // Todo el estímulo se mueve en el flanco de bajada, lejos del de subida que
  // muestrea el DUT. Soltado sobre el flanco activo, `pack_trigger` se puede
  // ver un ciclo de más y el empaquetador arma dos paquetes donde el banco
  // esperaba uno.
  task uart_byte;
    begin
      @(negedge clk); uart_tx_active = 1'b1;
      @(negedge clk); uart_tx_active = 1'b0;
                      uart_tx_done   = 1'b1;
      @(negedge clk); uart_tx_done   = 1'b0;
      @(negedge clk);
    end
  endtask

  // Mantiene el disparo exactamente `cycles` flancos activos.
  task trigger_for;
    input integer cycles;
    begin
      @(negedge clk);
      pack_trigger = 1'b1;
      repeat (cycles) @(posedge clk);
      @(negedge clk);
      pack_trigger = 1'b0;
    end
  endtask

  // Cuenta los pulsos de acuse hacia el secuenciador: tiene que haber uno por
  // paquete tomado, ni más ni menos.
  always @(negedge clk)
    if (reset_n && chunk_take) take_count = take_count + 1;

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  klv_packer PACKER (
    .clk            (clk),
    .reset_n        (reset_n),
    .telem_run      (telem_run),
    .pack_trigger   (pack_trigger),
    .resp_req       (resp_req),
    .resp_packet    (resp_packet),
    .resp_ack       (resp_ack),
    .chunk_packet   (chunk_packet),
    .chunk_len      (chunk_len),
    .chunk_valid    (chunk_valid),
    .chunk_take     (chunk_take),
    .klv_packet     (klv_packet),
    .klv_packet_len (klv_packet_len),
    .send_trigger   (send_trigger)
  );

  klv_tx TX_GEN (
    .clk             (clk),
    .reset_n         (reset_n),
    .start_packet_tx (send_trigger),
    .uart_tx_active  (uart_tx_active),
    .uart_tx_done    (uart_tx_done),
    .klv_packet      (klv_packet),
    .klv_packet_len  (klv_packet_len),
    .data_valid      (uart_data_valid),
    .packet_tx_done  (packet_tx_done),
    .klv_tx_byte     (klv_tx_byte)
  );

  //--------------------------------------------------------------------
  // Generación del clock
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.8: Transmisor KLV");
    $display("========================================");

    reset_n = 1'b0;
    telem_run = 1'b0;
    pack_trigger = 1'b0;
    resp_req = 1'b0;
    resp_packet = 96'h0;
    uart_tx_active = 1'b0;
    uart_tx_done = 1'b0;
    // Un pedazo de fila cualquiera: clave 0, cinco palabras (diez bytes).
    chunk_packet = {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444, 16'h2222, 16'h5555};
    chunk_len    = 8'd12;
    chunk_valid  = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Test 1: un pedazo de fila sale entero
    //------------------------------------------------------------------
    $display("  Empaquetando un pedazo de fila (clave 0)...");
    telem_run   = 1'b1;
    chunk_valid = 1'b1;
    // Dos ciclos: en el primero el selector pasa a telemetría y en el segundo
    // se arma. `command_case` se lee un ciclo más tarde de lo que se escribe.
    trigger_for(2);
    check("Packer initiated send", send_trigger == 1'b1);
    check("Packet length is 12 bytes", klv_packet_len == 8'd12);
    check("el secuenciador recibe un solo acuse", take_count == 1);

    // Test 2: Handshake de serialización
    $display("  Verifying Serialization...");
    wait(uart_data_valid);
    check("First byte ready (Header 0xFF)", klv_tx_byte == 8'hFF);

    uart_byte();

    wait(uart_data_valid);
    check("Segundo byte listo (key/length 0x0A)", klv_tx_byte == 8'h0A);

    check("Paquete KLV: clave 0, cinco palabras",
          klv_packet == {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444,
                         16'h2222, 16'h5555});

    //------------------------------------------------------------------
    // Test 2b: el paquete en vuelo no se puede corromper
    //------------------------------------------------------------------
    // El secuenciador cambia lo que ofrece en cuanto se le acusa el paquete.
    // Si klv_tx leyera `klv_packet` en vez de la copia que hizo al arrancar,
    // el resto de los bytes saldrían del paquete nuevo y la fila quedaría
    // mezclada. Se cambia la oferta a mitad de camino y se comprueba que los
    // bytes que faltan son los del paquete original.
    chunk_packet = {8'hFF, 8'h1A, 16'hAAAA, 16'hBBBB, 16'hCCCC, 16'hDDDD, 16'hEEEE};

    uart_byte();  // byte 2
    wait(uart_data_valid);
    check("byte 3 sigue siendo del paquete original", klv_tx_byte == 8'h11);
    uart_byte();
    wait(uart_data_valid);
    check("byte 4 sigue siendo del paquete original", klv_tx_byte == 8'h11);
    uart_byte();
    wait(uart_data_valid);
    check("byte 5 sigue siendo del paquete original", klv_tx_byte == 8'h33);

    // Se completa el paquete acusando byte a byte. Antes esto se saltaba
    // forzando TX_GEN.byte_index, pero un force/release sobre un registro que
    // la propia FSM maneja no se resuelve igual en todos los simuladores y
    // dejaba la secuencia colgada.
    tx_guard = 0;
    while (packet_tx_done !== 1'b1 && tx_guard < 20) begin
      uart_byte();
      tx_guard = tx_guard + 1;
    end
    check("Finalización de transmisión", packet_tx_done == 1'b1);

    //------------------------------------------------------------------
    // Test 2c: sin nada listo no se arma nada
    //------------------------------------------------------------------
    // Entre una fila y la siguiente pasan decenas de ciclos del lazo con el
    // transmisor libre. El empaquetador tiene que quedarse quieto, no repetir
    // el último paquete.
    chunk_valid  = 1'b0;
    take_count   = 0;
    trigger_for(10);
    check("sin pedazo listo no se acusa nada", take_count == 0);
    check("sin pedazo listo no se dispara el envio", send_trigger == 1'b0);
    chunk_valid  = 1'b1;
    chunk_packet = {8'hFF, 8'h0A, 16'h1111, 16'h3333, 16'h4444, 16'h2222, 16'h5555};

    //------------------------------------------------------------------
    // Test 3: la respuesta del banco de registros
    //------------------------------------------------------------------
    // El decodificador la entrega armada de punta a punta. El empaquetador
    // sólo la copia, la acusa y le da prioridad sobre la telemetría.
    $display("  Respuesta del banco de registros...");
    pack_trigger = 1'b0;
    resp_packet  = {8'hFF, 8'h4A, 8'h01, 8'h00, 8'h00, 8'h00,
                    32'h0000008E, 8'h34, 8'h12};
    resp_req     = 1'b1;
    repeat (4) @(posedge clk);   // deja cruzar el pedido los dos flip-flops

    // El disparo se pulsa, no se sostiene: sostenido, el empaquetador arma un
    // paquete por ciclo y send_trigger se queda en alto sin flancos.
    trigger_for(2);
    repeat (2) @(posedge clk);
    check("la respuesta desplaza a la telemetria",
          klv_packet == {8'hFF, 8'h4A, 8'h01, 8'h00, 8'h00, 8'h00,
                         32'h0000008E, 8'h34, 8'h12});
    check("la respuesta ocupa 12 bytes", klv_packet_len == 8'd12);
    check("el empaquetador acusa la respuesta", resp_ack == 1'b1);

    // Disparo único: aunque el pedido siga en alto y se vuelva a disparar, la
    // respuesta no puede salir de nuevo. Lo que sale es telemetría, y el
    // acuse sigue en pie porque el decodificador todavía no retiró el pedido.
    trigger_for(6);
    check("la respuesta no se repite mientras sigue acusada",
          klv_packet[87:80] == 8'h0A);
    check("el acuse sigue en pie hasta que baje el pedido", resp_ack == 1'b1);

    // Retirado el pedido, el acuse baja.
    resp_req = 1'b0;
    repeat (6) @(posedge clk);
    check("el acuse baja con el pedido", resp_ack == 1'b0);

    //------------------------------------------------------------------
    // Test 4: la respuesta no se repite despues de un hueco largo
    //------------------------------------------------------------------
    // El caso real, y el que la guarda del acuse sola no cubre: mientras el
    // paquete sale por la UART, pack_trigger se queda en bajo unos 130 us y
    // command_case no se actualiza. El acuse, en cambio, se retira en unos
    // 12 us. Si al liberarse el transmisor command_case siguiera apuntando a
    // la respuesta, saldria una segunda copia con datos viejos.
    $display("  Hueco largo entre paquetes...");
    resp_packet = {8'hFF, 8'h4A, 8'h02, 8'h00, 8'h00, 8'h13,
                   32'h01800000, 8'h56, 8'h78};
    resp_req    = 1'b1;
    repeat (4) @(posedge clk);
    trigger_for(2);                       // el transmisor se ocupa
    check("la segunda respuesta sale",
          klv_packet == {8'hFF, 8'h4A, 8'h02, 8'h00, 8'h00, 8'h13,
                         32'h01800000, 8'h56, 8'h78});

    // El decodificador cierra el handshake mientras el paquete todavia viaja.
    resp_req = 1'b0;
    repeat (10) @(posedge clk);
    check("el acuse ya se retiro", resp_ack == 1'b0);

    // Hueco largo, y recien despues se libera el transmisor.
    repeat (400) @(posedge clk);
    chunk_packet = {8'hFF, 8'h2A, 16'h9999, 16'h8888, 16'h7777, 16'h6666, 16'h5555};
    trigger_for(6);
    check("al liberarse el transmisor sale telemetria, no la respuesta vieja",
          klv_packet[87:80] == 8'h2A);

    //------------------------------------------------------------------
    // Test 5: con la telemetria parada no sale telemetria
    //------------------------------------------------------------------
    // El registro 0x01 en cero tiene que callar el enlace, que es lo que le
    // deja la UART entera a una exportación que todavía no arrancó.
    //
    // Puede colarse un paquete: `command_case` se lee un ciclo más tarde de lo
    // que se escribe, así que el primer disparo después de la parada todavía
    // ve la selección vieja. En la placa entera ni siquiera ese: el mismo bit
    // apaga el secuenciador, que baja `chunk_valid`, y el `if` de la rama no
    // arma nada. Acá `chunk_valid` está forzado en alto justamente para probar
    // el peor caso — una oferta rancia que el empaquetador debería ignorar.
    telem_run  = 1'b0;
    take_count = 0;
    trigger_for(10);
    check("parada, a lo sumo se cuela el paquete en vuelo", take_count <= 1);

    take_count = 0;
    trigger_for(10);
    check("parada, ya no se arma nada mas", take_count == 0);
    check("parada, no se dispara ningun envio", send_trigger == 1'b0);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" KLV TX: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
