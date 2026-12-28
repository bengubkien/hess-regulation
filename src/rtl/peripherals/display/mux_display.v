/**
 * @file mux_display.v
 * @brief Registered 8-to-1 multiplexer for 32-bit display signals.
 * @ingroup peripherals
 *
 * Maps `select = 3'b000..3'b111` to `data_1..data_8` with 1-cycle registration
 * to keep switch glitches off the display datapath.
 *
 * @param clk            Clock (`loop_clk`).
 * @param select         3-bit channel selector.
 * @param data_1..8      32-bit signed inputs.
 * @param data_selected  Registered selected output.
 */

`timescale 1ns / 1ps

module mux_display (
    clk,
    select,
    data_1,
    data_2,
    data_3,
    data_4,
    data_5,
    data_6,
    data_7,
    data_8,
    data_selected
);

  // Inputs
  input clk;
  input [2:0] select;
  input [31:0] data_1;
  input [31:0] data_2;
  input [31:0] data_3;
  input [31:0] data_4;
  input [31:0] data_5;
  input [31:0] data_6;
  input [31:0] data_7;
  input [31:0] data_8;

  // Outputs
  output signed [31:0] data_selected;


  // Internal registers
  reg signed [31:0] in_selected;  // holds the selected output

  // On each clock edge, pass the input chosen by
  // the value of select, and store it in in_selected.
  always @(posedge clk) begin
    case (select)
      3'b000: in_selected <= data_1;
      3'b001: in_selected <= data_2;
      3'b010: in_selected <= data_3;
      3'b011: in_selected <= data_4;
      3'b100: in_selected <= data_5;
      3'b101: in_selected <= data_6;
      3'b110: in_selected <= data_7;
      3'b111: in_selected <= data_8;
    endcase
  end

  // Drive the output from the register.
  assign data_selected = in_selected;

endmodule
