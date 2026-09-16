// Turns a raw ADC count into engineering units with an affine calibration:
//
//   scaled = GAIN * adc_raw + OFFSET
//
// Both in sfix32_En20, so GAIN/2^20 is volts (or amps) per count and
// OFFSET/2^20 is the value at count zero. GAIN is signed: the current channels
// have a negative slope because the sensor is inverted.
//
//   GAIN, OFFSET  Calibration line, sfix32_En20.
//   adc_raw       Raw ADC count, ufix12.
//   scaled        Physical quantity, sfix32_En20.

`timescale 1 ns / 1 ns

module adc_scaler #(
    parameter signed [31:0] GAIN   = 32'sd0,
    parameter signed [31:0] OFFSET = 32'sd0
) (
    input  wire        [11:0] adc_raw,
    output wire signed [31:0] scaled
);

  // The ADC count is always positive; it is sign-extended to 13 bits so the
  // product with a negative gain resolves as signed.
  wire signed [12:0] raw_signed;
  wire signed [44:0] product;

  assign raw_signed = {1'b0, adc_raw};
  assign product    = GAIN * raw_signed;

  // The product is truncated to 32 bits before the offset is added.
  assign scaled     = $signed(product[31:0]) + OFFSET;

endmodule
