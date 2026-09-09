//======================================================================
//
// @file       tb_uart_rx_framing.v
// @brief      Testbench de validación de trama para el receptor UART.
//
// @author     bengubkien
// @date       2026-08-18
//
//======================================================================

//======================================================================
// @module    tb_uart_rx_framing
// @brief     Verifica que solo se acepten tramas con bit de parada válido.
//
// @details
// El receptor no comprobaba el bit de parada: cualquier ráfaga de ruido con
// forma de byte generaba un data_valid y el decodificador la trataba como un
// comando. Con el convertidor conmutando a 20 kHz eso alcanzaba para cambiar
// la señal transmitida o dejar colgada la FSM de referencias.
//
// Este banco inyecta tramas directamente sobre la línea serie (no en lazo
// cerrado con el transmisor) para poder construir tramas mal formadas.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_uart_rx_framing ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD   = 20;                        // 50 MHz
  parameter CLKS_PER_BIT = 54;                        // 921600 baudios
  parameter BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD; // 1080 ns

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg        clk = 1'b0;
  reg        serial_line = 1'b1;   // la línea en reposo está en alto
  wire       data_valid;
  wire [7:0] received_byte;

  reg        dv_seen = 1'b0;
  reg        clear_dv = 1'b0;

  //--------------------------------------------------------------------
  // Infraestructura de prueba
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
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

  // Inyecta una trama completa. stop_level = 1 produce una trama válida.
  task send_frame;
    input [7:0] b;
    input       stop_level;
    integer i;
    begin
      // Se baja en el flanco de bajada y no justo despues del de subida: el
      // proceso que lleva dv_seen despierta en el mismo flanco que esta tarea
      // y el orden entre los dos no esta definido, asi que bajandolo ahi el
      // borrado se pierde segun el simulador. Con Icarus se perdia, y la
      // trama rechazada de la prueba 2 aparecia con el dv_seen de la 1.
      clear_dv = 1'b1;
      @(posedge clk);
      @(negedge clk);
      clear_dv = 1'b0;
      serial_line = 1'b0;                 // bit de inicio
      #(BIT_PERIOD);
      for (i = 0; i < 8; i = i + 1) begin
        serial_line = b[i];
        #(BIT_PERIOD);
      end
      serial_line = stop_level;           // bit de parada
      #(BIT_PERIOD);
      serial_line = 1'b1;                 // vuelta al reposo
      #(2 * BIT_PERIOD);
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) DUT (
    .clk           (clk),
    .serial_data   (serial_line),
    .data_valid    (data_valid),
    .received_byte (received_byte)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  // received_byte se actualiza un ciclo después de data_valid, así que se
  // registra el pulso y el byte se comprueba una vez terminada la trama.
  always @(posedge clk) begin
    if (clear_dv) dv_seen <= 1'b0;
    else if (data_valid) dv_seen <= 1'b1;
  end

  //--------------------------------------------------------------------
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.8: Validación de trama UART RX");
    $display("========================================");

    #(4 * BIT_PERIOD);

    // Prueba 1: trama bien formada
    $display("  Trama válida 0xA5 (bit de parada en alto)...");
    send_frame(8'hA5, 1'b1);
    check("se acepta una trama válida", dv_seen == 1'b1);
    check("el byte recibido es 0xA5", received_byte == 8'hA5);

    // Prueba 2: bit de parada en bajo -> trama inválida
    $display("  Trama con bit de parada en bajo (0x3C)...");
    send_frame(8'h3C, 1'b0);
    check("se rechaza una trama sin bit de parada", dv_seen == 1'b0);
    check("received_byte no cambia tras una trama rechazada",
          received_byte == 8'hA5);

    // Prueba 3: el receptor sigue operativo tras rechazar una trama
    $display("  Trama válida 0x09 después del rechazo...");
    send_frame(8'h09, 1'b1);
    check("el receptor se recupera tras una trama inválida", dv_seen == 1'b1);
    check("el byte recibido es 0x09", received_byte == 8'h09);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Trama UART RX: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display("TODAS LAS PRUEBAS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
