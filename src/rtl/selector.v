

module reloj (
    clk_in,
    clk_out
);

  input clk_in;  //Clock de entrada del FPGA de entrada (Pin 17).
  output reg clk_out = 1;  //Señal de salida (Se debe asignar un estado lógico).

  reg [17:0] contador = 0;  //Variable Contador equivale a 25 millones de estados.

  always @(posedge clk_in) begin
    contador = contador + 1'b1;  //0.5 segundos LED encendido
    if (contador == 125000) begin
      contador = 0;
      clk_out  = ~clk_out;  //0.5 segundos LED apagado
    end
  end

endmodule

module switch (
    clk,
    sw,
    in1,
    in2,
    in3,
    in4,
    out
);

  input clk;
  input [1:0] sw;
  input [12:0] in1;
  input [12:0] in2;
  input [12:0] in3;
  input [12:0] in4;
  output [12:0] out;

  reg [12:0] out;

  always @(posedge clk) begin
    case (sw)
      2'b00: out = in1;
      2'b01: out = in2;
      2'b10: out = in3;
      2'b11: out = in4;
    endcase
  end

endmodule

module selector_display (
    clk,
    sw,
    in1,
    in2,
    in3,
    in4,
    in5,
    in6,
    in7,
    in8,
    out
);

  input clk;
  input [2:0] sw;
  input [31:0] in1;
  input [31:0] in2;
  input [31:0] in3;
  input [31:0] in4;
  input [31:0] in5;
  input [31:0] in6;
  input [31:0] in7;
  input [31:0] in8;
  output signed [31:0] out;

  reg signed [31:0] in_selected;

  //reg [12:0] out;

  always @(posedge clk) begin
    case (sw)
      3'b000: in_selected = in1;
      3'b001: in_selected = in2;
      3'b010: in_selected = in3;
      3'b011: in_selected = in4;
      3'b100: in_selected = in5;
      3'b101: in_selected = in6;
      3'b110: in_selected = in7;
      3'b111: in_selected = in8;
    endcase
  end

  assign out = in_selected;

endmodule
