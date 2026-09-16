// Synchronous 8-to-1 multiplexer for 32-bit buses.
//
// select 3'b000 picks data_1 through to 3'b111 for data_8. Registered, so the
// output follows one clock later. That is deliberate: it keeps select glitches
// off the display path.
//
//   clk            Clock.
//   select         Which input to pass.
//   data_1..8      Data inputs.
//   data_selected  Selected output.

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
