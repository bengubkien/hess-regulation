//======================================================================
//
// @file       tb_uart_transceiver.v
// @brief      Testbench para el transceptor UART.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_uart_transceiver
// @brief     Verifica el transmisor y receptor UART en configuración loopback.
//
// @details
// Valida la correcta temporización del baud rate y la integridad de los
// datos enviados y recibidos. Se prueban envíos simples y ráfagas
// (back-to-back) de bytes a 115200 baudios.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_uart_transceiver ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20; // 50 MHz clock
  parameter CLKS_PER_BIT     = 434; // 50MHz / 115200 baud = 434.02

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg        clk;
  reg        tx_dv;
  reg  [7:0] tx_byte;
  wire       tx_active;
  wire       tx_serial;
  wire       tx_done;

  wire       rx_dv;
  wire [7:0] rx_byte;

  //--------------------------------------------------------------------
  // Infraestructura de prueba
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
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s (Actual: %h)", name, rx_byte);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) TX_INST (
    .clk          (clk),
    .data_valid   (tx_dv),
    .byte_to_send (tx_byte),
    .tx_active    (tx_active),
    .serial_data  (tx_serial),
    .tx_done      (tx_done)
  );

  uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) RX_INST (
    .clk           (clk),
    .serial_data   (tx_serial), // Loopback
    .data_valid    (rx_dv),
    .received_byte (rx_byte)
  );

  //--------------------------------------------------------------------
  // Generación de reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Secuencia de prueba
  //--------------------------------------------------------------------
  // Sobre el pulso de data_valid hacia el transmisor: se levanta, se espera el
  // flanco de subida que el transmisor muestrea, y recien se baja en el flanco
  // de BAJADA siguiente.
  //
  // Bajarlo justo despues del @(posedge clk), que es lo que habia, es una
  // condicion de carrera: el proceso de este banco y el always del transmisor
  // despiertan los dos en ese mismo flanco, y el orden entre ellos no esta
  // definido. Si el banco corre primero, tx_dv ya vale 0 cuando el transmisor
  // lo lee y la trama no sale nunca. Con Icarus pasa exactamente eso: el
  // banco se cuelga en el primer wait(rx_dv) con la FSM del receptor sin
  // salir de reposo.
  initial begin
    $display("========================================");
    $display(" Fase 1.6: UART Loopback");
    $display("========================================");

    // Estado inicial
    tx_dv = 1'b0;
    tx_byte = 8'h00;
    repeat (10) @(posedge clk);

    // Prueba 1: Enviar 0xA5
    $display("  Enviando 0xA5...");
    tx_byte = 8'hA5;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // ver la nota del pulso de data_valid
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk); // Asegurar que received_byte está actualizado
    check("Byte recibido coincide con 0xA5", rx_byte == 8'hA5);
    wait(tx_done);
    @(posedge clk);



    // Prueba 2: Enviar 0x5A
    $display("  Enviando 0x5A...");
    tx_byte = 8'h5A;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // ver la nota del pulso de data_valid
    tx_dv = 1'b0;

    wait(rx_dv);
    repeat (2) @(posedge clk);
    check("Byte recibido coincide con 0x5A", rx_byte == 8'h5A);
    wait(tx_done);
    @(posedge clk);


    // Prueba 3: Múltiples bytes
    $display("  Enviando bytes consecutivos...");
    tx_byte = 8'h12;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // ver la nota del pulso de data_valid
    tx_dv = 1'b0;
    wait(tx_done);
    @(posedge clk);
    
    tx_byte = 8'h34;
    tx_dv = 1'b1;
    @(posedge clk);
    @(negedge clk);  // ver la nota del pulso de data_valid
    tx_dv = 1'b0;
    
    wait(rx_dv); // Wait for 0x34
    repeat (2) @(posedge clk);
    check("Verificación de recepción de 0x34", rx_byte == 8'h34);



    //------------------------------------------------------------------
    // Resumen  
    //------------------------------------------------------------------
    $display("========================================");
    $display(" UART: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODAS LAS PRUEBAS APROBADAS");
    $display("========================================");
    $stop;
  end

endmodule
