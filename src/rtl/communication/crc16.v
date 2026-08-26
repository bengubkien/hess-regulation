//======================================================================
//
// @file       crc16.v
// @brief      Acumulador CRC-16/MODBUS de un byte por ciclo, usado por las
//             tramas de comando y por los paquetes de respuesta.
//
// @author     bengubkien
// @date       2026-08-26
//
//======================================================================


//======================================================================
// @module    crc16
// @brief     CRC-16 con el polinomio reflejado 0xA001 e inicio en 0xFFFF.
//
// @details
// Es el CRC de Modbus RTU. Se eligió porque está tabulado en todas partes,
// hay implementaciones de referencia con las que contrastar y la versión
// bit a bit cabe en una función combinacional de ocho etapas.
//
// El módulo consume un byte por ciclo de reloj. `init` arranca un cálculo
// nuevo: si además `data_valid` está en alto, el byte de esa misma entrada
// es el primero del mensaje, de modo que el byte de sincronismo no necesita
// un ciclo aparte.
//
// El resultado queda registrado, así que está disponible el ciclo siguiente
// al último byte consumido. Quien lo use debe esperar ese ciclo antes de
// leer `crc`.
//
// Orden en el cable: los dos bytes van con el menos significativo primero,
// como en Modbus. La conversión no la hace este módulo; acá sólo sale el
// valor de 16 bits.
//
// @port      clk         - Entrada,  1-bit, Reloj del sistema.
// @port      init        - Entrada,  1-bit, Reinicia el acumulador a 0xFFFF.
// @port      data_valid  - Entrada,  1-bit, Consume `data_in` en este ciclo.
// @port      data_in     - Entrada,  8-bit, Byte a incorporar al cálculo.
// @port      crc         - Salida ,  16-bit, Valor acumulado, registrado.
//======================================================================
`timescale 1ns / 1ps

module crc16 (
    input  wire        clk       ,
    input  wire        init      ,
    input  wire        data_valid,
    input  wire [ 7:0] data_in   ,
    output wire [15:0] crc
);

  localparam [15:0] CRC_INIT = 16'hFFFF;
  localparam [15:0] CRC_POLY = 16'hA001;  // 0x8005 reflejado

  reg [15:0] crc_r = CRC_INIT;

  assign crc = crc_r;

  // Ocho desplazamientos con XOR condicional. Es la forma bit a bit del CRC
  // de Modbus: cuesta una función combinacional y ninguna tabla en memoria.
  function [15:0] crc_next;
    input [15:0] crc_in ;
    input [ 7:0] byte_in;
    reg    [15:0] acc   ;
    integer       i     ;
    begin
      acc = crc_in ^ {8'h00, byte_in};
      for (i = 0; i < 8; i = i + 1) begin
        if (acc[0]) acc = (acc >> 1) ^ CRC_POLY;
        else acc        = (acc >> 1)           ;
      end
      crc_next = acc;
    end
  endfunction

  always @(posedge clk) begin
    if (init) begin
      // Un `init` con dato es "empezá de nuevo y tomá este byte". Es el caso
      // del byte de sincronismo, que entra en el cálculo como cualquier otro.
      crc_r <= (data_valid) ? crc_next(CRC_INIT, data_in) : CRC_INIT;
    end else if (data_valid) begin
      crc_r <= crc_next(crc_r, data_in);
    end
  end

endmodule
