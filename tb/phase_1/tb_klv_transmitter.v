//======================================================================
//
// @file       tb_klv_transmitter.v
// @brief      Testbench para el empaquetador y transmisor KLV.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_klv_transmitter
// @brief     Verifica la serialización de telemetría en formato KLV.
//
// @details
// Valida la integración de los módulos klv_packer y klv_tx:
// 1. Correcto empaquetamiento de datos según el comando recibido.
// 2. Handshake de transmisión byte a byte hacia el módulo UART.
// 3. Verificación de cabeceras (0xFF) y longitudes de paquete.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_klv_transmitter ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 20; // 50 MHz

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         clk;
  reg         reset_n;
  reg  [7:0]  data_command;
  reg         pack_trigger;

  reg         resp_req;
  reg  [95:0] resp_packet;
  wire        resp_ack;

  reg  [15:0] i_sc, v_sc, i_bat, v_bus, v_bat;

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
  // Instanciación del DUT
  //--------------------------------------------------------------------
  klv_packer PACKER (
    .clk            (clk),
    .reset_n        (reset_n),
    .data_command   (data_command),
    .pack_trigger   (pack_trigger),
    .resp_req       (resp_req),
    .resp_packet    (resp_packet),
    .resp_ack       (resp_ack),
    .i_sc           (i_sc),
    .v_sc           (v_sc),
    .i_bat          (i_bat),
    .v_bus          (v_bus),
    .v_bat          (v_bat),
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
    data_command = 8'h00;
    pack_trigger = 1'b0;
    resp_req = 1'b0;
    resp_packet = 96'h0;
    uart_tx_active = 1'b0;
    uart_tx_done = 1'b0;
    i_sc = 16'h1111; v_sc = 16'h2222; i_bat = 16'h3333; v_bus = 16'h4444;
    v_bat = 16'h5555;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;

    // Test 1: Empaquetar todos los datos (comando 0x07)
    $display("  Empaquetando todos los datos (0x07)...");
    data_command = 8'h07;
    pack_trigger = 1'b1;
    repeat (2) @(posedge clk);
    pack_trigger = 1'b0;
    
    @(posedge send_trigger);
    check("Packer initiated send", send_trigger == 1'b1);
    check("Packet length is 12 bytes", klv_packet_len == 8'd12);
    
    // Test 2: Handshake de serialización
    $display("  Verifying Serialization...");
    wait(uart_data_valid);
    check("First byte ready (Header 0xFF)", klv_tx_byte == 8'hFF);
    
    // Emular el envío del byte UART
    uart_tx_active = 1'b1; @(posedge clk);
    uart_tx_active = 1'b0;
    uart_tx_done = 1'b1;   @(posedge clk);
    uart_tx_done = 1'b0;
    
    wait(uart_data_valid);
    check("Segundo byte listo (key/length 0x7A)", klv_tx_byte == 8'h7A);

    // El paquete completo: cabecera, clave/longitud y las cinco muestras.
    check("Paquete KLV: 5 senales, v_bat",
          klv_packet == {8'hFF, 8'h7A, 16'h1111, 16'h3333, 16'h4444, 16'h2222, 16'h5555});

    // Se completa el paquete acusando byte a byte. Antes esto se saltaba
    // forzando TX_GEN.byte_index, pero un force/release sobre un registro que
    // la propia FSM maneja no se resuelve igual en todos los simuladores y
    // dejaba la secuencia colgada.
    tx_guard = 0;
    while (packet_tx_done !== 1'b1 && tx_guard < 20) begin
      uart_tx_active = 1'b1; @(posedge clk);
      uart_tx_active = 1'b0;
      uart_tx_done   = 1'b1; @(posedge clk);
      uart_tx_done   = 1'b0;
      repeat (2) @(posedge clk);
      tx_guard = tx_guard + 1;
    end
    check("Finalización de transmisión", packet_tx_done == 1'b1);

    //------------------------------------------------------------------
    // Test 3: la respuesta del banco de registros
    //------------------------------------------------------------------
    // El decodificador la entrega armada de punta a punta. El empaquetador
    // sólo la copia, la acusa y le da prioridad sobre la telemetría.
    $display("  Respuesta del banco de registros...");
    pack_trigger = 1'b0;
    data_command = 8'h07;              // telemetría corriendo
    resp_packet  = {8'hFF, 8'h8A, 8'h01, 8'h00, 8'h00, 8'h00,
                    32'h0000008E, 8'h34, 8'h12};
    resp_req     = 1'b1;
    repeat (4) @(posedge clk);   // deja cruzar el pedido los dos flip-flops

    // El disparo se pulsa, no se sostiene: sostenido, el empaquetador arma un
    // paquete por ciclo y send_trigger se queda en alto sin flancos.
    pack_trigger = 1'b1;
    repeat (2) @(posedge clk);
    pack_trigger = 1'b0;
    repeat (2) @(posedge clk);
    check("la respuesta desplaza a la telemetria",
          klv_packet == {8'hFF, 8'h8A, 8'h01, 8'h00, 8'h00, 8'h00,
                         32'h0000008E, 8'h34, 8'h12});
    check("la respuesta ocupa 12 bytes", klv_packet_len == 8'd12);
    check("el empaquetador acusa la respuesta", resp_ack == 1'b1);

    // Disparo único: aunque el pedido siga en alto y se vuelva a disparar, la
    // respuesta no puede salir de nuevo. Lo que sale es telemetría, y el
    // acuse sigue en pie porque el decodificador todavía no retiró el pedido.
    pack_trigger = 1'b1;
    repeat (6) @(posedge clk);
    pack_trigger = 1'b0;
    check("la respuesta no se repite mientras sigue acusada",
          klv_packet[87:80] == 8'h7A);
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
    resp_packet = {8'hFF, 8'h8A, 8'h02, 8'h00, 8'h00, 8'h13,
                   32'h01800000, 8'h56, 8'h78};
    resp_req    = 1'b1;
    repeat (4) @(posedge clk);
    pack_trigger = 1'b1;
    repeat (3) @(posedge clk);
    pack_trigger = 1'b0;                  // el transmisor se ocupa
    check("la segunda respuesta sale",
          klv_packet == {8'hFF, 8'h8A, 8'h02, 8'h00, 8'h00, 8'h13,
                         32'h01800000, 8'h56, 8'h78});

    // El decodificador cierra el handshake mientras el paquete todavia viaja.
    resp_req = 1'b0;
    repeat (10) @(posedge clk);
    check("el acuse ya se retiro", resp_ack == 1'b0);

    // Hueco largo, y recien despues se libera el transmisor.
    repeat (400) @(posedge clk);
    data_command = 8'h05;                 // otra telemetria, para distinguir
    pack_trigger = 1'b1;
    repeat (6) @(posedge clk);
    pack_trigger = 1'b0;
    check("al liberarse el transmisor sale telemetria, no la respuesta vieja",
          klv_packet[87:80] == 8'h54);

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
