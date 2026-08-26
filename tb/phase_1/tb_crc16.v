//======================================================================
//
// @file       tb_crc16.v
// @brief      Testbench para el acumulador CRC-16/MODBUS.
//
// @author     bengubkien
// @date       2026-08-26
//
//======================================================================

//======================================================================
// @module    tb_crc16
// @brief     Verifica el CRC contra vectores conocidos.
//
// @details
// Los vectores son los mismos que están en
// `hess-gui/interfaz/serial_protocol/framing.py`, en CRC_VECTORS. Esa
// duplicación es a propósito: es lo único que mantiene atadas las dos
// implementaciones mientras no haya un documento de protocolo compartido. Si
// una de las dos cambia, una de las dos suites falla.
//
// El primero es el valor de control canónico del CRC-16/MODBUS ("123456789"),
// que no salió de ninguna de las dos implementaciones y por eso no puede
// pasar por acuerdo entre ellas.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_crc16 ();

  parameter CLK_PERIOD = 20;  // 50 MHz

  reg         clk       ;
  reg         init      ;
  reg         data_valid;
  reg  [ 7:0] data_in   ;
  wire [15:0] crc       ;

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
  // DUT
  //--------------------------------------------------------------------
  crc16 DUT (
      .clk       (clk       ),
      .init      (init      ),
      .data_valid(data_valid),
      .data_in   (data_in   ),
      .crc       (crc       )
  );

  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // Un byte por ciclo. El estímulo cambia en el flanco de bajada, de modo
  // que está quieto cuando el DUT lo muestrea.
  //--------------------------------------------------------------------
  task feed;
    input       first;  // arranca un mensaje nuevo
    input [7:0] b    ;
    begin
      @(negedge clk);
      init       = first;
      data_valid = 1'b1 ;
      data_in    = b    ;
      @(negedge clk);
      init       = 1'b0;
      data_valid = 1'b0;
    end
  endtask

  // Los siete bytes de una trama de comando, sin el CRC.
  task feed_command;
    input [ 7:0] op   ;
    input [ 7:0] addr ;
    input [31:0] value;
    begin
      feed(1'b1, 8'hAA          );
      feed(1'b0, op             );
      feed(1'b0, addr           );
      feed(1'b0, value[31:24]   );
      feed(1'b0, value[23:16]   );
      feed(1'b0, value[15: 8]   );
      feed(1'b0, value[ 7: 0]   );
    end
  endtask

  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1: CRC-16/MODBUS");
    $display("========================================");

    init       = 1'b0;
    data_valid = 1'b0;
    data_in    = 8'b0;
    @(negedge clk);

    //------------------------------------------------------------------
    // Valor de control canónico: "123456789" -> 0x4B37
    //------------------------------------------------------------------
    feed(1'b1, 8'h31); feed(1'b0, 8'h32); feed(1'b0, 8'h33);
    feed(1'b0, 8'h34); feed(1'b0, 8'h35); feed(1'b0, 8'h36);
    feed(1'b0, 8'h37); feed(1'b0, 8'h38); feed(1'b0, 8'h39);
    check("valor de control canonico 0x4B37", crc == 16'h4B37);

    //------------------------------------------------------------------
    // Vectores de trama, iguales a los de framing.CRC_VECTORS
    //------------------------------------------------------------------
    // AA 01 00 00 00 00 04  ->  0x1811   (escribir 4 en la configuracion)
    feed_command(8'h01, 8'h00, 32'h00000004);
    check("AA 01 00 00 00 00 04 -> 0x1811", crc == 16'h1811);

    // AA 02 13 00 00 00 00  ->  0x2B95   (leer la referencia del bus)
    feed_command(8'h02, 8'h13, 32'h00000000);
    check("AA 02 13 00 00 00 00 -> 0x2B95", crc == 16'h2B95);

    // AA 01 13 01 80 00 00  ->  0x0C95   (escribir 24.0 V en Q12.20)
    feed_command(8'h01, 8'h13, 32'h01800000);
    check("AA 01 13 01 80 00 00 -> 0x0C95", crc == 16'h0C95);

    // La respuesta al primer vector, con la cabecera KLV incluida.
    feed(1'b1, 8'hFF); feed(1'b0, 8'h8A); feed(1'b0, 8'h01);
    feed(1'b0, 8'h00); feed(1'b0, 8'h00); feed(1'b0, 8'h00);
    feed(1'b0, 8'h00); feed(1'b0, 8'h00); feed(1'b0, 8'h00);
    feed(1'b0, 8'h04);
    check("FF 8A 01 00 00 00 00 00 00 04 -> 0x9D9A", crc == 16'h9D9A);

    //------------------------------------------------------------------
    // init sin dato deja el acumulador en 0xFFFF
    //------------------------------------------------------------------
    @(negedge clk);
    init       = 1'b1;
    data_valid = 1'b0;
    @(negedge clk);
    init = 1'b0;
    check("init sin dato reinicia a 0xFFFF", crc == 16'hFFFF);

    //------------------------------------------------------------------
    // Un bit cambiado tiene que cambiar el CRC. Un CRC que no detecta un
    // error de un bit es peor que no tener ninguno: lo certifica.
    //------------------------------------------------------------------
    feed_command(8'h01, 8'h00, 32'h00000005);  // el 04 de arriba, un bit
    check("un bit distinto da otro CRC", crc != 16'h1811);

    feed_command(8'h01, 8'h02, 32'h00000004);  // direccion 0x00 -> 0x02
    check("otra direccion da otro CRC", crc != 16'h1811);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" CRC16: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FALLIDOS ***", fail_count);
    else $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
