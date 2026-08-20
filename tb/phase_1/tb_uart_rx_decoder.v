//======================================================================
//
// @file       tb_uart_rx_decoder.v
// @brief      Testbench para el decodificador UART RX.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_uart_rx_decoder
// @brief     Verifica la decodificación de comandos y reconstrucción de referencias.
//
// @details
// Este testbench valida:
// 1. Recepción de comandos simples.
// 2. Reconstrucción de referencias de 32 bits a partir de bytes UART.
// 3. Verificación de la limitación de pendiente (slew rate) en referencias críticas.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_uart_rx_decoder ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20; // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000; // 5 us (200 kHz)

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg         clk_50;
  reg         clk_loop;
  reg         reset_n;
  reg         ref_load;
  reg         data_valid;
  reg  [7:0]  received_byte;
  reg         ref_sent;
  
  wire [7:0]  rx_command;
  wire [7:0]  tx_ref;
  wire [31:0] i_sc_ref;
  wire [31:0] i_bat_ref;
  wire [31:0] v_sc_ref;
  wire [31:0] v_bus_ref;

  //--------------------------------------------------------------------
  // Infraestructura de prueba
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
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  // Tarea para simular la llegada de un byte UART
  task send_byte;
    input [7:0] b;
    begin
      received_byte = b;
      data_valid = 1'b1;
      @(posedge clk_50);
      data_valid = 1'b0;
      repeat (5) @(posedge clk_50); // Pequeño espacio
    end
  endtask

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  uart_rx_decoder DUT (
    .clk           (clk_loop),
    .clk_50        (clk_50),
    .reset_n       (reset_n),
    .ref_load      (ref_load),
    .data_valid    (data_valid),
    .received_byte (received_byte),
    .ref_sent      (ref_sent),
    .rx_command    (rx_command),
    .tx_ref        (tx_ref),
    .i_sc_ref      (i_sc_ref),
    .i_bat_ref     (i_bat_ref),
    .v_sc_ref      (v_sc_ref),
    .v_bus_ref     (v_bus_ref)
  );

  //--------------------------------------------------------------------
  // Generación de reloj
  //--------------------------------------------------------------------
  initial clk_50 = 1'b0;
  always #(CLK_50MHz_PERIOD/2) clk_50 = ~clk_50;

  initial clk_loop = 1'b0;
  always #(CLK_LOOP_PERIOD/2) clk_loop = ~clk_loop;

  //--------------------------------------------------------------------
  // Secuencia de prueba
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.7: Decodificador UART RX");
    $display("========================================");

    reset_n = 1'b0;
    ref_load = 1'b0;
    data_valid = 1'b0;
    ref_sent = 1'b0;
    repeat (10) @(posedge clk_50);
    reset_n = 1'b1;

    // Prueba 1: Comando simple (0x05)
    $display("  Enviando comando 0x05...");
    send_byte(8'h05);
    check("rx_command coincide con 0x05", rx_command == 8'h05);

    // Prueba 2: Actualización de referencia (Comando 8: i_sc_ref)
    // Enviando 0x08 seguido de 0x12, 0x34, 0x56, 0x78
    $display("  Enviando actualización de referencia (0x08) -> 0x12345678...");
    send_byte(8'h08); // Header
    send_byte(8'h12); // Byte 3
    send_byte(8'h34); // Byte 2
    send_byte(8'h56); // Byte 1
    send_byte(8'h78); // Byte 0
    
    // Pulse ref_load para aplicar
    repeat (5) @(posedge clk_loop);
    ref_load = 1'b1;
    @(posedge clk_loop);
    ref_load = 1'b0;
    repeat (5) @(posedge clk_loop);

    check("i_sc_ref coincide con 0x12345678", i_sc_ref == 32'h12345678);

    // Prueba 3: Verificación del limitador de pendiente para v_bus_ref
    // Enviando 0x0B (v_bus_ref) -> 10.0V (10 * 2^20 = 10485760 = 0x00A00000)
    $display("  Enviando actualización de referencia v_bus_ref (0x0B) -> 10.0V...");
    send_byte(8'h0B);
    send_byte(8'h00);
    send_byte(8'hA0);
    send_byte(8'h00);
    send_byte(8'h00);

    ref_load = 1'b1;
    @(posedge clk_loop);
    ref_load = 1'b0;
    
    // Verificación de que no salta inmediatamente a 10V
    check("v_bus_ref no ha saltado inmediatamente", v_bus_ref < 32'h00A00000);
    
    // Espera para el slewing (0.001 paso por clock)
    // Para saltar 10V (10485760 unidades) a 0.001*2^20 (1048 unidades) por clock
    // necesita ~10000 clocks.
    repeat (5000) @(posedge clk_loop);
    $display("  Después 5000 ciclos de reloj: v_bus_ref = %0d", v_bus_ref);
    check("v_bus_ref está a medio camino", v_bus_ref > 32'h00400000 && v_bus_ref < 32'h00600000);
    
    repeat (6000) @(posedge clk_loop);
    check("v_bus_ref llegó 10V", v_bus_ref == 32'h00A00000);


    //------------------------------------------------------------------
    // Prueba 4: Robustez ante bytes espurios en la línea RX
    //------------------------------------------------------------------
    // Un byte por encima de 0x0F no corresponde a ningún comando. Antes se
    // cargaba en tx_ref, el empaquetador se quedaba sin caso válido y la
    // telemetría se detenía por completo.
    $display("  Enviando byte no reconocido (0x9A)...");
    send_byte(8'h9A);
    check("tx_ref no se carga con un byte invalido", tx_ref == 8'h00);
    check("rx_command no se altera", rx_command == 8'h05);

    // La FSM debe seguir aceptando comandos normales despues del byte espurio
    send_byte(8'h03);
    check("comando valido tras byte espurio", rx_command == 8'h03);

    //------------------------------------------------------------------
    // Prueba 5: Timeout de una referencia truncada
    //------------------------------------------------------------------
    // Un byte espurio en el rango 8-11 dejaba la FSM esperando cuatro bytes
    // que nunca llegaban, sin salida posible salvo reprogramar la FPGA.
    $display("  Enviando comando de referencia (0x09) sin los datos...");
    send_byte(8'h09);
    repeat (5100000) @(posedge clk_50); // > BYTE_TIMEOUT (5000000 ciclos = 100 ms)

    // Si la FSM se recupero, una referencia completa posterior debe cargarse
    send_byte(8'h08);
    send_byte(8'hAA);
    send_byte(8'hBB);
    send_byte(8'hCC);
    send_byte(8'hDD);
    ref_load = 1'b1;
    @(posedge clk_loop);
    ref_load = 1'b0;
    repeat (4) @(posedge clk_loop);
    check("la FSM se recupera de una referencia truncada",
          i_sc_ref == 32'hAABBCCDD);

    //------------------------------------------------------------------
    // Prueba 6: Reset de la FSM
    //------------------------------------------------------------------
    // reset_n esta cableado al habilitador de comunicaciones: bajarlo debe
    // devolver la FSM a IDLE aunque este esperando bytes de una referencia.
    $display("  Dejando la FSM esperando y aplicando reset...");
    send_byte(8'h0A);                   // pide referencia, no se envian datos
    repeat (10) @(posedge clk_50);
    reset_n = 1'b0;
    repeat (4) @(posedge clk_50);
    reset_n = 1'b1;
    repeat (4) @(posedge clk_50);

    check("rx_command se limpia con el reset", rx_command == 8'h00);
    send_byte(8'h07);
    check("la FSM responde tras el reset", rx_command == 8'h07);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" Decodificador: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display("TODAS LAS PRUEBAS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
