`timescale 1 ns / 1 ns

module filtro
          (
           input clk,
           input reset,
           input signed  [31:0] filtro_in,
           output signed [31:0] filtro_out
          );

//    --->  X ----------b0----------> + -----Z1------> Y
//                                    |          |
//                                    |          |
//                                    |          |
//                                    |----a1----|

  reg signed  [31:0] 	z1_a;
  wire signed [31:0] 	z1_a_next;
  wire signed [63:0] 	b_out;
  wire signed [64:0] 	a_out;
  wire signed [31:0] 	a1;
  wire signed [31:0] 	b0;

  localparam NB_INPUT   = 32; //! NB of input
  localparam NBF_INPUT  = 20; //! NBF of input
  localparam NB_OUTPUT  = 32; //! NB of output
  localparam NBF_OUTPUT = 20; //! NBF of output
  localparam NB_COEFF   = 32; //! NB of Coefficients
  localparam NBF_COEFF  = 30; //! NBF of Coefficients
  localparam NB_ADD     = NB_COEFF  + NB_INPUT + 1;
  localparam NBF_ADD    = NBF_COEFF + NBF_INPUT;
  localparam NBI_ADD    = NB_ADD    - NBF_ADD;
  localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;
  localparam NB_SAT     = (NBI_ADD) - (NBI_OUTPUT);

  // assign b0 = 0.0471238898;
  // assign a1 = 0.9528761102;
  assign b0 = 32'h030413EB; //32,30 frac 
  assign a1 = 32'h3CFBEC14; //32,30 frac 

  assign b_out     = filtro_in * b0; // 64,50 = 32,20 * 32,30
  assign a_out     = b_out + filtro_out * a1;        // 65,50 = 64,50 + 32,20 * 32,30

  assign z1_a_next = ( ~|a_out[NB_ADD-1 -: NB_SAT+1] || &a_out[NB_ADD-1 -: NB_SAT+1]) ? a_out[NB_ADD-(NBI_ADD-NBI_OUTPUT) - 1 -: NB_OUTPUT] :
                    (a_out[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};

  assign filtro_out = z1_a;

  always @ (posedge clk or posedge reset) begin
    if (reset) begin
      z1_a <= 32'd0;
    end 
    else begin
        z1_a <= z1_a_next;
    end
  end
endmodule  // filtro

