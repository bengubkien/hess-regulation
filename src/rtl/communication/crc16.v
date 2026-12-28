/**
 * @file crc16.v
 * @brief Byte-serial CRC-16/MODBUS accumulator (poly 0xA001, init 0xFFFF).
 * @ingroup communication
 *
 * Folds one byte per clock; asserting `init` and `data_valid` together starts
 * a new frame with the first byte in a single cycle. Registered output is valid
 * one clock after the final byte.
 *
 * @param clk         Clock (50 MHz).
 * @param init        Resets accumulator to `0xFFFF`.
 * @param data_valid  Folds `data_in` on this clock edge.
 * @param data_in     Input byte.
 * @param crc         Registered 16-bit CRC (transmitted LSB-first on the wire).
 */

`timescale 1ns / 1ps

module crc16 (
    input  wire        clk       ,
    input  wire        init      ,
    input  wire        data_valid,
    input  wire [ 7:0] data_in   ,
    output wire [15:0] crc
);

  localparam [15:0] CRC_INIT = 16'hFFFF;
  localparam [15:0] CRC_POLY = 16'hA001;  // reflected 0x8005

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
