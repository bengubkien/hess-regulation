/**
 * @file seg7_decoder.v
 * @brief Rate-limited hex/character to seven-segment decoder (common anode).
 * @ingroup peripherals
 *
 * Decodes `0-9`, `A` ('A'), `B` ('U' for V), `E` (blank), and `F` ('-') into
 * active-low segments, refreshing once every 125,000 clocks (2 Hz / 0.5 s on
 * the 250 kHz `loop_clk`) for readable human updates.
 *
 * @param clk         Clock (`loop_clk`, 250 kHz).
 * @param hex_digit   4-bit character code (`0x0..0xF`).
 * @param seg7_digit  7-bit active-low segment pattern.
 */

module seg7_decoder (
    clk,
    seg7_digit,
    hex_digit
);

  //--------------------------------------------------------------------
  // Inputs
  //--------------------------------------------------------------------
  input clk;
  input [3:0] hex_digit;

  //--------------------------------------------------------------------
  // Outputs
  //--------------------------------------------------------------------
  output [6:0] seg7_digit;

  //--------------------------------------------------------------------
  // Internal registers
  //--------------------------------------------------------------------
  reg [ 6:0] seg7_digit;  // Output pattern.
  reg [17:0] contador = 0;  // Slows the update rate.


  //--------------------------------------------------------------------
  // Decoder
  //--------------------------------------------------------------------
  // This block updates seg7_digit at a reduced rate.
  always @(posedge clk) begin

    // Only decode when the counter reaches its limit.
    contador = contador + 1'b1;
    if (contador == 125000) begin
      contador = 0;

      // Lookup table.
      case (hex_digit)
        4'h1: seg7_digit = 7'b1111001;  // ---t----
        4'h2: seg7_digit = 7'b0100100;  // |	  |
        4'h3: seg7_digit = 7'b0110000;  // lt	 rt
        4'h4: seg7_digit = 7'b0011001;  // |	  |
        4'h5: seg7_digit = 7'b0010010;  // ---m----
        4'h6: seg7_digit = 7'b0000010;  // |	  |
        4'h7: seg7_digit = 7'b1111000;  // lb	 rb
        4'h8: seg7_digit = 7'b0000000;  // |	  |
        4'h9: seg7_digit = 7'b0011000;  // ---b----
        4'ha: seg7_digit = 7'b0001000;  // capital A
        4'hb: seg7_digit = 7'b1000001;  // capital U
        4'hc: seg7_digit = 7'b1000110;
        4'hd: seg7_digit = 7'b0100001;
        4'he: seg7_digit = 7'b1111111;  // blank
        4'hf: seg7_digit = 7'b0111111;  // minus sign
        4'h0: seg7_digit = 7'b1000000;
      endcase
    end
  end

endmodule
