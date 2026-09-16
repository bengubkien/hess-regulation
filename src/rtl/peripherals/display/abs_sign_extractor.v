// Scales a fixed-point signal and splits out its magnitude and sign, for the
// display.
//
// 1. Autorange: the input is multiplied by a gain chosen each clock. At or
//    above 100.0 (sfix32_En16) the gain is 10, below it 100. This keeps the
//    value in a range the four digits can show.
// 2. Magnitude: the absolute value of the scaled signal; its integer part
//    (the top 16 bits) goes to data_abs.
// 3. Sign: data_sign is 1 when the value is positive or zero, 0 when negative.
//
// Synchronous, because the gain selection is registered.

`timescale 1 ns / 1 ns

module abs_sign_extractor (
    clk,
    data_signed,
    data_abs,
    data_sign
);

  // Inputs 
  input clk;
  input signed [31:0] data_signed;

  // Outputs
  output [15:0] data_abs;
  output data_sign;

  // Internal signals
  // Scaling
  reg  signed [15:0] disp_gain  = 16'sb0000_0000_0000_0000; // selected display gain
  wire signed [47:0] scale_out_temp;  // gain * input
  wire signed [31:0] scale_out;  // Resultado escalado, truncado a 32 bits.

  // Magnitude
  wire signed [32:0] Abs_y;  // |scaled signal|
  wire [15:0] data_abs1;  // integer part of the magnitude

  // Sign
  wire signed [31:0] data_sign1;  // signum: -1, 0 or 1
  wire Compare_To_Zero_out1;  // final comparison to a boolean

  // Logic

  // 1. Autorange: pick the display gain.
  always @(posedge clk) begin
    // Threshold = 100.0 in sfix32_En16
    if (data_signed >= 32'sb0000_0000_0110_0100_0000_0000_0000_0000) begin
      disp_gain <= 16'd10;  // small gain for large values
    end else begin
      disp_gain <= 16'd100;  // large gain for small values
    end
  end

  // 2. Apply the selected gain.
  assign scale_out_temp = disp_gain * data_signed;
  // Truncate the product to 32 bits.
  assign scale_out = scale_out_temp[31:0];

  // 3. Magnitude of the scaled signal.
  assign Abs_y = (scale_out < 32'sb00000000000000000000000000000000  ?  - ({scale_out[31], scale_out}) : {scale_out[31], scale_out});
  // Take the integer part, the top 16 bits, of the magnitude.  
  assign data_abs1 = Abs_y[31:16];
  assign data_abs = data_abs1;

  // 4. Sign of the scaled signal, via signum.
  assign data_sign1 = (scale_out > 32'sb00000000000000000000000000000000 ? 32'sb00000000000000000000000000000001 :
              (scale_out < 32'sb00000000000000000000000000000000 ? 32'sb11111111111111111111111111111111 :
              32'sb00000000000000000000000000000000));

  // Turn the signum result into a plain boolean, 1 when >= 0.
  assign Compare_To_Zero_out1 = data_sign1 >= 32'sb00000000000000000000000000000000;
  assign data_sign = Compare_To_Zero_out1;

endmodule
