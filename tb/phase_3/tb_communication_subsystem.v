//======================================================================
//
// @file       tb_communication_subsystem.v
// @brief      Testbench de integración completa para el subsistema de comunicaciones.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_communication_subsystem
// @brief     Verifica el flujo completo: Comando UART -> Decodificador -> KLV -> TX.
//
// @details
// Valida la integración de todos los módulos de comunicación:
// 1. Recepción de comandos desde una "PC" simulada.
// 2. Decodificación y actualización de referencias internas.
// 3. Respuesta automática con tramas KLV conteniendo telemetría.
// 4. Verificación de la integridad de los datos en el lazo completo de ida y vuelta.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_communication_subsystem ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_50MHz_PERIOD = 20;   // 50 MHz
  parameter CLK_LOOP_PERIOD  = 5000; // 5 us
  parameter CLKS_PER_BIT     = 100;  // Alta velocidad para simulación

  //--------------------------------------------------------------------
  // Señales
  //--------------------------------------------------------------------
  reg clk;
  reg clk_loop;
  reg reset_n;
  reg ref_load;
  
  // Entradas
  reg        pc_tx_dv;
  reg  [7:0] pc_tx_byte;
  wire       pc_to_fpga_serial;
  
  // Salidas
  wire       fpga_to_pc_serial;
  wire       pc_rx_dv;
  wire [7:0] pc_rx_byte;

  // Interconexiones
  wire rx_dv_pulse;
  wire [7:0] rx_byte_bus;
  wire [7:0] rx_command;
  wire [7:0] tx_ref;
  wire [31:0] i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref;
  
  wire [79:0] klv_packet;
  wire [7:0]  klv_len;
  wire        init_tx;
  wire        klv_uart_dv;
  wire [7:0]  klv_tx_byte;
  wire        klv_tx_active_wire;
  wire        klv_tx_done_wire;
  wire        bytes_sent;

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

  task pc_send_byte;
    input [7:0] b;
    begin
      pc_tx_byte = b;
      pc_tx_dv = 1'b1;
      @(posedge clk);
      pc_tx_dv = 1'b0;
      wait(RX_FPGA.data_valid);
      @(posedge clk);
    end
  endtask

  //--------------------------------------------------------------------
  // Módulos de FPGA
  //--------------------------------------------------------------------

  //--------------------------------------------------------------------
  // Instanciación del DUT
  //--------------------------------------------------------------------
  communication_subsystem DUT (
    .clk              (clk),
    .loop_clk         (clk_loop),
    .enable           (reset_n),
    .ref_load_trigger (ref_load),
    .uart_rx_pin      (pc_to_fpga_serial),
    .uart_tx_pin      (fpga_to_pc_serial),
    // Datos de prueba estáticos para telemetría
    .adc_channel_1    (12'hAAA), // i_sc
    .adc_channel_2    (12'hBBB), // v_sc
    .adc_channel_3    (12'hCCC), // i_bat
    .adc_channel_4    (12'hDDD), // v_bus
    // Salidas de referencia
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref)
  );

  //--------------------------------------------------------------------
  // Módulos "PC" simulados (la tasa de baudios debe coincidir con los 54 clks/bit del DUT)
  //--------------------------------------------------------------------
  localparam BAUD_CLKS = 54;

  uart_tx #(.CLKS_PER_BIT(BAUD_CLKS)) TX_PC (
    .clk          (clk),
    .data_valid   (pc_tx_dv),
    .byte_to_send (pc_tx_byte),
    .tx_active    (),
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
  // Secuencia de pruebas
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 3.3: Subsistema de comunicaciones");
    $display("========================================");

    reset_n = 1'b0;
    ref_load = 1'b0;
    pc_tx_dv = 1'b0;
    repeat (10) @(posedge clk);
    reset_n = 1'b1;

    //------------------------------------------------------------------
    // Prueba 1: Solicitud de datos
    //------------------------------------------------------------------
    // Esperado: 0xFF, 0x12, 0xAA, 0xAA
    $display("  Sending Req: i_sc (0x01)...");
    pc_send_byte(8'h01);
    
    // Esperar respuesta en PC RX
    wait(pc_rx_dv); 
    repeat (2) @(posedge clk);
    check("Resp Part 1: Header 0xFF", pc_rx_byte == 8'hFF);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 2: Key/Len 0x12", pc_rx_byte == 8'h12);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 3: Data MSB 0xAA", pc_rx_byte == 8'hAA);
    wait(!pc_rx_dv);

    wait(pc_rx_dv);
    repeat (2) @(posedge clk);
    check("Resp Part 4: Data LSB 0xAA", pc_rx_byte == 8'hAA);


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
