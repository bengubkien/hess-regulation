// Diffeomorphic decoupling: turns the super-twisting action into duty cycles.
//
// The STC output is not a duty cycle. It is an action living in the space of
// the surface derivative (w in the Simulink model, nu in the thesis). Getting
// a duty cycle out of it means dividing by the plant input gain, and that gain
// depends on v_bus and the currents, so it cannot be folded into a constant.
// Without this block lambda has to absorb the 1/b itself, which is why the
// undecoupled gains are of order 1 rather than the thesis's 1.7e5.
//
// The equations, from the Simulink subsystem:
//
//     u_1 = -L_BL * w_1 / v_bus
//
//     u_2 = ( w_2 - u_1 * i_bat / C_bus )
//           / ( i_sc / C_bus - k_2 * v_bus / L_SC )
//
// Triangular: channel 1 is solved first and its result feeds channel 2. That
// u_1 * i_bat / C_bus term is the cross coupling the thesis points out, the
// one that puts the battery converter's action into the bus surface dynamics.
//
// Scale of w
// ----------
// stc.v saturates its action at +/-1.0 (sfix21_En20), but the surface
// derivative space needs values around 2.4e5. Rather than reformat the whole
// STC datapath, that output is treated as a normalised w and scaled here:
//
//     w_i = w_hat_i * 2^W_SHIFT_i
//
// A constant scale reintroduces no operating-point dependence: what varies
// (v_bus, i_sc, i_bat) is still genuinely divided. The consequence is that the
// RTL gains are the thesis ones divided by 2^W_SHIFT, and the same division
// applies to lambda_0, lambda_min and omega in the adaptive law. zeta and mu
// are untouched, so the adaptation dynamics are preserved exactly.
//
// Denominator limits
// ------------------
// Both denominators can pass through zero, and not only at startup:
//
//   - v_bus starts at zero before the bus is precharged.
//   - The channel 2 denominator vanishes at i_sc = k_2*v_bus*C_bus/L_SC, which
//     for this plant is 13.2 A at 24 V and 26.4 A at 48 V. Those are ordinary
//     supercapacitor currents.
//
// So the singularity sits inside the operating region, not at some odd edge.
// That is a property of the published decoupling, not of this implementation:
// the thesis assumes the input matrix is invertible over the operating region,
// and this is where it stops being so.
//
// The answer here is to bound each denominator away from zero, keeping its
// sign. The quotient near the singularity is not correct, but it is bounded,
// and duty_cycle_calculator saturates it to 0-90 % afterwards, so nothing
// unreasonable reaches the power stage. Marking the data invalid and freezing
// the duty would be more correct and a good deal more logic; if the clamp
// turns out to be a nuisance on the bench, that is the way to go.
//
//   V_BUS_MIN  Lower bound on |v_bus|, En20.
//   DEN2_MIN   Lower bound on |denominator 2|, En8.
//   W1_SHIFT   Channel 1 scale: w_1 = w_hat_1 * 2^W1_SHIFT.
//   W2_SHIFT   Channel 2 scale.
//
//   w_1, w_2   STC actions, sfix21_En20, normalised to +/-1.0.
//   i_bat      Battery current, sfix32_En20.
//   i_sc       Supercapacitor current, sfix32_En20.
//   v_bus      Bus voltage, sfix32_En20.
//   u_1, u_2   Duty cycles, sfix21_En20.
//   clamped    One bit per channel: the limit is active. Diagnostic only.

`timescale 1ns / 1ps

module decoupling #(
    // 5 V. Below that the bus is in no condition to be controlled, so the
    // value of the quotient does not matter as long as it is bounded.
    parameter signed [31:0] V_BUS_MIN = 32'sd5242880,   // 5.0 in En20
    // 1000 V/s in En8. The typical denominator is around 9700, so the limit
    // only acts near the singularity.
    parameter signed [31:0] DEN2_MIN  = 32'sd256000,    // 1000.0 in En8
    // 2^18 = 262144, the order of b_1 = v_bus/L_BL = 2.4e5.
    parameter integer       W1_SHIFT  = 18,
    // 2^13 = 8192, the order of b_2 at the operating point (~9.7e3).
    parameter integer       W2_SHIFT  = 13
) (
    input  wire signed [20:0] w_1    ,
    input  wire signed [20:0] w_2    ,
    input  wire signed [31:0] i_bat  ,
    input  wire signed [31:0] i_sc   ,
    input  wire signed [31:0] v_bus  ,
    output wire signed [20:0] u_1    ,
    output wire signed [20:0] u_2    ,
    output wire        [ 1:0] clamped
);

  //------------------------------------------------------------------
  // Plant constants
  //------------------------------------------------------------------
  // L_BL = L_SC = 200e-6 H, C_bus = 2200e-6 F, k_2 = 0.05.
  //
  // Each is stored with the fractional bits its own product needs, not in a
  // common format.
  localparam signed [63:0] L_EN32      = 64'sd858993;    // 200e-6 in En32
  localparam signed [63:0] INV_C_EN12  = 64'sd1861818;   // 1/2200e-6 in En12
  localparam signed [63:0] K2_OVER_L   = 64'sd250;       // k_2/L_SC = 250, integer

  //------------------------------------------------------------------
  // Channel 1:  u_1 = -L_BL * w_1 / v_bus
  //------------------------------------------------------------------
  // w_hat_1 arrives in En20, is shifted W1_SHIFT places to get w_1, multiplied
  // by L in En32 and brought back to En20.
  wire signed [63:0] w1_ext    = {{43{w_1[20]}}, w_1};
  wire signed [63:0] w1_scaled = w1_ext <<< W1_SHIFT;
  wire signed [63:0] num1_full = (w1_scaled * L_EN32) >>> 32;
  wire signed [31:0] num1      = num1_full[31:0];

  // Bound v_bus keeping its sign. The bus is positive in operation; the
  // negative case is covered in case the measurement crosses zero on noise.
  wire               vb_neg   = v_bus[31];
  wire signed [31:0] vb_mag   = vb_neg ? -v_bus : v_bus;
  wire               vb_small = (vb_mag < V_BUS_MIN);
  wire signed [31:0] vb_c     = vb_small ? (vb_neg ? -V_BUS_MIN : V_BUS_MIN)
                                         : v_bus;

  wire signed [31:0] q1;
  divider #(.WIDTH(32), .FRAC(20)) DIV_U1 (
      .num (num1),
      .den (vb_c),
      .quot(q1  )
  );

  wire signed [31:0] u1_full = -q1;

  //------------------------------------------------------------------
  // Channel 2
  //------------------------------------------------------------------
  // Numerator and denominator both go to En8. The divider gives an En20
  // quotient as long as its two inputs share a format, so the intermediate
  // format only has to be wide enough for the values, not the result.

  // i / C_bus, in En8: En20 * En12 = En32, shifted down 24.
  wire signed [63:0] isc_ext   = {{32{i_sc[31]}},  i_sc};
  wire signed [63:0] ibat_ext  = {{32{i_bat[31]}}, i_bat};
  wire signed [63:0] isc_ovC   = (isc_ext  * INV_C_EN12) >>> 24;
  wire signed [63:0] ibat_ovC  = (ibat_ext * INV_C_EN12) >>> 24;

  // k_2 * v_bus / L_SC = 250 * v_bus, en En8: En20 * En0 = En20, se baja 12.
  wire signed [63:0] vb_ext    = {{32{v_bus[31]}}, v_bus};
  wire signed [63:0] k2vb_ovL  = (vb_ext * K2_OVER_L) >>> 12;

  wire signed [63:0] den2_full = isc_ovC - k2vb_ovL;
  wire signed [31:0] den2      = den2_full[31:0];

  wire               d2_neg   = den2[31];
  wire signed [31:0] d2_mag   = d2_neg ? -den2 : den2;
  wire               d2_small = (d2_mag < DEN2_MIN);
  wire signed [31:0] den2_c   = d2_small ? (d2_neg ? -DEN2_MIN : DEN2_MIN)
                                         : den2;

  // u_1 * i_bat / C_bus, in En8: En20 * En8 = En28, shifted down 20.
  wire signed [63:0] u1_ext    = {{32{u1_full[31]}}, u1_full};
  wire signed [63:0] cross     = (u1_ext * ibat_ovC) >>> 20;

  // w_hat_2 in En20, scaled by 2^W2_SHIFT and brought to En8: the net shift
  // is W2_SHIFT - 12.
  wire signed [63:0] w2_ext    = {{43{w_2[20]}}, w_2};
  wire signed [63:0] w2_en8    = (W2_SHIFT >= 12) ? (w2_ext <<< (W2_SHIFT - 12))
                                                  : (w2_ext >>> (12 - W2_SHIFT));
  wire signed [63:0] num2_full = w2_en8 - cross;
  wire signed [31:0] num2      = num2_full[31:0];

  wire signed [31:0] u2_full;
  divider #(.WIDTH(32), .FRAC(20)) DIV_U2 (
      .num (num2  ),
      .den (den2_c),
      .quot(u2_full)
  );

  //------------------------------------------------------------------
  // Saturate to +/-1.0 (sfix21_En20)
  //------------------------------------------------------------------
  // duty_cycle_calculator saturates again later, but clamping here stops a
  // huge quotient from wrapping when it is cut to 21 bits.
  localparam signed [31:0] SAT_POS = 32'sd1048575;   //  0.999999
  localparam signed [31:0] SAT_NEG = -32'sd1048576;  // -1.0

  function signed [20:0] saturate;
    input signed [31:0] x;
    begin
      // The limits are sliced from the 32-bit constants rather than written
      // again in 21: 21'sh100000 is the right value but is a 24-bit literal
      // truncated to 21, and the warning that produces is exactly the one
      // that makes you doubt a saturation constant.
      if (x > SAT_POS)      saturate = SAT_POS[20:0];
      else if (x < SAT_NEG) saturate = SAT_NEG[20:0];
      else                  saturate = x[20:0];
    end
  endfunction

  // Both duty cycles come out negated with respect to Simulink, because the
  // two plants do not mean the same thing by "u". In the model u is the
  // complement of the duty; here d is the low-side switch duty, which is what
  // pwm_generator wants. So d = 1 - u_simulink and B_ours = -B_simulink:
  //
  //     d = B_ours^-1 * w = -B_simulink^-1 * w = -u_simulink
  //
  // Only the output is negated. The u_1 feeding the cross term stays in the
  // Simulink convention, because that term is internal to the matrix inverse
  // and not an action on the plant.
  //
  // Without this negation the loop feeds back positive and diverges.
  assign u_1 = saturate(-u1_full);
  assign u_2 = saturate(-u2_full);

  assign clamped = {d2_small, vb_small};

endmodule
