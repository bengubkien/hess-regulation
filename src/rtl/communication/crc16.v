// CRC-16/MODBUS accumulator, one byte per clock. Used by the command frames
// and by the response packets.
//
// Reflected polynomial 0xA001, starting at 0xFFFF. Modbus RTU's CRC, chosen
// because it is tabulated everywhere, there are reference implementations to
// check against, and the bitwise version fits in an eight-stage combinational
// function.
//
// init starts a new calculation. If data_valid is high in the same cycle, that
// byte is the first of the message, so the sync byte needs no separate cycle.
//
// The result is registered, so it is available the cycle after the last byte
// is consumed. Callers must wait that cycle before reading crc.
//
// On the wire the two bytes go least significant first, as in Modbus. This
// module does not do that conversion; it only produces the 16-bit value.
//
//   clk         Clock.
//   init        Reset the accumulator to 0xFFFF.
//   data_valid  Consume data_in this cycle.
//   data_in     Byte to fold in.
//   crc         Accumulated value, registered.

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

  // Eight shifts with a conditional XOR: the bitwise form of the Modbus CRC.
  // Costs one combinational function and no lookup table.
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
      // init with data means "start over and take this byte". That is the
      // sync byte, which folds into the calculation like any other.
      crc_r <= (data_valid) ? crc_next(CRC_INIT, data_in) : CRC_INIT;
    end else if (data_valid) begin
      crc_r <= crc_next(crc_r, data_in);
    end
  end

endmodule
