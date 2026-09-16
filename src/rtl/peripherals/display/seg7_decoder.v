// Decodes one hex digit to a seven-segment pattern.
//
// A lookup table for 0-9 plus a few characters for A-F ('A', 'U' for V, '-'
// for a minus sign). Output is active low, for common-anode displays.
//
// Not combinational: an internal counter only decodes every 125000 clocks,
// about 400 Hz at 50 MHz. That keeps switching activity down at the cost of
// latency on the output.
//
//   clk         Clock.
//   hex_digit   Digit to decode, 0x0 to 0xF.
//   seg7_digit  Segment pattern, active low.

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
        4'hf: seg7_digit = 7'b0111111;  // Signo menos. seg7_digit = 7'b0001110;
        4'h0: seg7_digit = 7'b1000000;
      endcase
    end
  end

endmodule
