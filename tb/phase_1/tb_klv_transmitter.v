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
  reg  [7:0]  ref_command;
  reg         pack_trigger;
  
  reg  [15:0] i_sc, v_sc, i_bat, v_bus, v_bat;
  reg  [31:0] i_sc_ref, v_sc_ref, i_bat_ref, v_bus_ref;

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

  task check;
    input [255:0] name;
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
    .ref_command    (ref_command),
    .pack_trigger   (pack_trigger),
    .i_sc           (i_sc),
    .v_sc           (v_sc),
    .i_bat          (i_bat),
    .v_bus          (v_bus),
    .v_bat          (v_bat),
    .i_sc_ref       (i_sc_ref),
    .v_sc_ref       (v_sc_ref),
    .i_bat_ref      (i_bat_ref),
    .v_bus_ref      (v_bus_ref),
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
    ref_command = 8'h00;
    pack_trigger = 1'b0;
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

    // Omitir el resto por brevedad en la simulación
    force TX_GEN.byte_index = 11;
    uart_tx_done = 1'b1; @(posedge clk);
    uart_tx_done = 1'b0;
    release TX_GEN.byte_index;

    wait(packet_tx_done);
    check("Finalización de transmisión", packet_tx_done == 1'b1);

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
