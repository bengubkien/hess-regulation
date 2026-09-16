// Super-twisting controller, a second-order sliding mode law:
//
//   u      = -lambda * |s|^0.5 * sign(s) + z
//   dz/dt  = -alpha * sign(s)
//
// Originally HDL Coder output. The pipeline and the integrator step have both
// been reworked by hand, so regenerating from the model undoes them. The
// square root is combinational (see sqrt.v), which is why nothing here holds
// state except the integrator the algorithm asks for.
//
//   clk     System clock.
//   reset   Asynchronous, active high.
//   s       Sliding surface, sfix32_En20.
//   alpha   Integral gain, sfix32_En12.
//   lambda  Proportional gain, sfix32_En12.
//   u       Control action, sfix21_En20.

`timescale 1 ns / 1 ns

module stc
          (clk,
           reset,
           s,
           alpha,
           lambda,
           u);


  input   clk;
  input   reset;
  input   signed [31:0] s;  // sfix32_En20
  input   signed [31:0] alpha;  // sfix32_En12
  input   signed [31:0] lambda;  // sfix32_En12
  output  signed [20:0] u;  // sfix21_En20


  wire signed [32:0] Abs_y;  // sfix33_En20
  wire signed [32:0] Abs_cast;  // sfix33_En20
  wire signed [31:0] Abs_out1;  // sfix32_En20
  wire signed [31:0] Sqrt_out1;  // sfix32_En20
  wire signed [63:0] Product_mul_temp;  // sfix64_En32
  wire signed [31:0] Product_out1;  // sfix32_En20
  wire signed [31:0] Sign_out1;  // int32
  wire signed [63:0] Product2_mul_temp;  // sfix64_En20
  wire signed [31:0] Product2_out1;  // sfix32_En20
  wire signed [63:0] Product1_out1;  // sfix64_En12
  wire signed [63:0] Discrete_Time_Integrator_step_mul;  // sfix64_En40
  wire signed [47:0] Discrete_Time_Integrator_step;  // sfix48_En32
  reg signed [47:0] Discrete_Time_Integrator_x_reg = 48'sd0;  // sfix48_En32
  wire signed [48:0] Discrete_Time_Integrator_u_add;  // sfix49_En32
  wire signed [47:0] Discrete_Time_Integrator_u_sat;  // sfix48_En32
  wire signed [31:0] Discrete_Time_Integrator_z;  // sfix32_En20
  wire signed [32:0] Sum_add_cast;  // sfix33_En20
  wire signed [32:0] Sum_add_cast_1;  // sfix33_En20
  wire signed [32:0] Sum_add_temp;  // sfix33_En20
  wire signed [20:0] Sum_out1;  // sfix21_En20


  //--------------------------------------------------------------------
  // 1. Nonlinear proportional term: -lambda * |s|^0.5 * sign(s)
  //--------------------------------------------------------------------

  assign Abs_cast = {s[31], s};
  assign Abs_y = (s < 32'sb00000000000000000000000000000000 ?  - (Abs_cast) :
              {s[31], s});
  assign Abs_out1 = Abs_y[31:0];

  Sqrt u_Sqrt (.din(Abs_out1),   // sfix32_En20
               .dout(Sqrt_out1)  // sfix32_En20
               );

  assign Product_mul_temp = lambda * Sqrt_out1;
  assign Product_out1 = Product_mul_temp[43:12];

  assign Sign_out1 = (s > 32'sb00000000000000000000000000000000 ? 32'sb00000000000000000000000000000001 :
              (s < 32'sb00000000000000000000000000000000 ? 32'sb11111111111111111111111111111111 :
              32'sb00000000000000000000000000000000));

  assign Product2_mul_temp = Product_out1 * Sign_out1;
  assign Product2_out1 = Product2_mul_temp[31:0];

  //--------------------------------------------------------------------
  // 2. Integral term: z = integral(-alpha * sign(s))
  //--------------------------------------------------------------------

  // The integrator step is alpha * Ts, written by hand rather than taken from
  // HDL Coder, whose constant was about 200000x too small and truncated the
  // increment to zero for any alpha below 47.7. Without this the law is not a
  // super-twisting at all but the proportional part alone, which cannot hold
  // the equilibrium duty without a standing error.
  //
  // The accumulator is En32 in 48 bits, not En20: at En20 a small alpha still
  // rounds away (alpha = 0.2 is less than one LSB per cycle), so the effective
  // gain would not be the one written. The output takes a slice.
  localparam signed [34:0] TS_STEP = 35'sd1125899907;  // Ts * 2^20, in En28

  assign Product1_out1 = Sign_out1 * alpha;

  assign Discrete_Time_Integrator_step_mul = Product1_out1 * TS_STEP;
  assign Discrete_Time_Integrator_step = Discrete_Time_Integrator_step_mul >>> 28;

  assign Discrete_Time_Integrator_u_add = Discrete_Time_Integrator_x_reg
                                        + Discrete_Time_Integrator_step;

  // Symmetric integrator limits, in duty cycle units. The control action
  // saturates at +/-1.0 and the loop is open there; without a limit z keeps
  // growing for as long as that lasts and has to unwind before the control
  // responds again, which is ordinary integrator windup.
  //
  // Twice the output range leaves room for z to hold the operating point with
  // some correction on top, and bounds the unwind to about 1/(alpha*Ts)
  // cycles.
  localparam signed [47:0] Z_MAX =  48'sd8589934592;  // +2.0 in En32
  localparam signed [47:0] Z_MIN = -48'sd8589934592;  // -2.0 in En32

  assign Discrete_Time_Integrator_u_sat =
      (Discrete_Time_Integrator_u_add > Z_MAX) ? Z_MAX :
      (Discrete_Time_Integrator_u_add < Z_MIN) ? Z_MIN :
      Discrete_Time_Integrator_u_add[47:0];

  always @(posedge clk or posedge reset)
    begin : Discrete_Time_Integrator_reg_process
      if (reset == 1'b1) begin
        Discrete_Time_Integrator_x_reg <= 48'sd0;
      end
      else begin
        Discrete_Time_Integrator_x_reg <= Discrete_Time_Integrator_u_sat;
      end
    end

  // En32 to En20 is twelve bits less. With the limits above the value fits in
  // 32 bits comfortably, so the slice cannot clip.
  assign Discrete_Time_Integrator_z = Discrete_Time_Integrator_x_reg[43:12];

  //--------------------------------------------------------------------
  // 3. Final sum and output saturation
  //--------------------------------------------------------------------

  assign Sum_add_cast = {Product2_out1[31], Product2_out1};
  assign Sum_add_cast_1 = {Discrete_Time_Integrator_z[31], Discrete_Time_Integrator_z};
  assign Sum_add_temp = - ($signed(Sum_add_cast) + $signed(Sum_add_cast_1));
  
  // Saturate to +/-1.0 (sfix21_En20)
  assign Sum_out1 = ((Sum_add_temp[32] == 1'b0) && (Sum_add_temp[31:20] != 12'b000000000000) ? 21'sb011111111111111111111 :
              ((Sum_add_temp[32] == 1'b1) && (Sum_add_temp[31:20] != 12'b111111111111) ? 21'sb100000000000000000000 :
              $signed(Sum_add_temp[20:0])));

  assign u = Sum_out1;

endmodule
