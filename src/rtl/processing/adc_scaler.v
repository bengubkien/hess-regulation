/**
 * @file adc_scaler.v
 * @brief Affine calibration scaler from raw 12-bit ADC count to fixed point.
 * @ingroup processing
 *
 * Computes `scaled = GAIN * adc_raw + OFFSET` in `sfix32_En20`. `GAIN` is
 * signed to support inverted current sensors (negative slope).
 *
 * @param GAIN     Calibration slope per count, `sfix32_En20`.
 * @param OFFSET   Zero-count intercept, `sfix32_En20`.
 * @param adc_raw  Unsigned 12-bit ADC count.
 * @param scaled   Physical quantity, `sfix32_En20`.
 */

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
