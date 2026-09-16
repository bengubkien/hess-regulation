// Feedforward component of the duty cycle, from the input and output voltages.
//
// For a boost converter the ideal ratio is V_out / V_in = 1 / (1 - D), so:
//
//   D_feedforward = 1 - (v_sc / v_bus_ref)
//
// Combinational, using a fixed-point division. Guards against division by zero
// and saturates the result. With enable low the output is zero.
//
//   v_sc            Converter input voltage, sfix32_En20.
//   v_bus_ref       Output voltage reference, sfix32_En20.
//   enable          1 enables the feedforward, 0 forces the output to zero.
//   control_action  Feedforward duty component, ufix12_En12.

`timescale 1 ns / 1 ns

module feedforward_voltage (
    input  signed [31:0] v_sc,
    input  signed [31:0] v_bus_ref,
    input                enable,
    output        [11:0] control_action
);

  //------------------------------------------------------------------
  // Internal signals
  //------------------------------------------------------------------
  // The '1 - v_sc' term
  wire signed [31:0] Data_Type_Conversion1_out1;  // v_bus_ref reformatted
  wire signed [31:0] Sum1_sub_cast;  // v_bus_ref reformatted for the subtraction
  wire signed [31:0] Sum1_out1;  // Division numerator, v_bus_ref - v_sc
  wire signed [32:0] Sum1_out1_dtc;  // Sign-extended numerator

  // Division
  reg signed  [31:0] Divide2_out1;  // Division result, saturated
  reg signed  [32:0] Divide2_c;  // Division result before saturation
  reg signed  [32:0] Divide2_div_temp;  // Division temporary

  // Output
  wire        [11:0] Data_Type_Conversion2_out1;  // Resultado final ajustado a 12 bits


  //------------------------------------------------------------------
  // Calculation
  //------------------------------------------------------------------

  // D = 1 - (v_sc / v_bus_ref), i.e. (v_bus_ref - v_sc) / v_bus_ref.

  // 1. Denominator, v_bus_ref.
  // Reformat v_bus_ref.
  assign Data_Type_Conversion1_out1 = {{15{v_bus_ref[31]}}, v_bus_ref[31:15]};
  assign Sum1_sub_cast = {Data_Type_Conversion1_out1[16:0], 15'b000000000000000};
  assign Sum1_out1 = Sum1_sub_cast - v_sc;

  // 2. Numerator: v_bus_ref - v_sc
  assign Sum1_out1_dtc = {Sum1_out1[31], Sum1_out1};

  // 3. Combinational division: (v_bus_ref - v_sc) / v_bus_ref
  // Combinational divider with a guard against division by zero.
  always @(Data_Type_Conversion1_out1, Sum1_out1_dtc) begin
    Divide2_div_temp = 33'sh0;
    // Division-by-zero guard
    if (Data_Type_Conversion1_out1 == 32'sb0) begin
      if (Sum1_out1_dtc < 33'sh0) begin
        Divide2_c = 33'sh100000000;  // minimum when the numerator is negative
      end else begin
        Divide2_c = 33'sh0FFFFFFFF;  // maximum when the numerator is positive
      end
    end else begin
      // Divide
      Divide2_div_temp = Sum1_out1_dtc / Data_Type_Conversion1_out1;
      Divide2_c = Divide2_div_temp;
    end
    // Saturate the quotient
    if ((Divide2_c[32] == 1'b0) && (Divide2_c[31] != 1'b0)) begin
      Divide2_out1 = 32'sb01111111111111111111111111111111;  // saturate high
    end else if ((Divide2_c[32] == 1'b1) && (Divide2_c[31] != 1'b1)) begin
      Divide2_out1 = 32'sb10000000000000000000000000000000;  // saturate low
    end else begin
      Divide2_out1 = Divide2_c[31:0];
    end
  end

  // 4. Convert to the output format, ufix12_En12.
  assign Data_Type_Conversion2_out1 = Divide2_out1[14:3];

  // 5. Enable or disable the feedforward output.
  assign control_action = (enable) ? Data_Type_Conversion2_out1 : 12'b0000_0000_0000;

endmodule

