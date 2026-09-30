// Adaptive law for the super-twisting gains: lambda rises outside the tube,
// falls inside it, with a floor and a ceiling.
//
// Per channel, from the thesis:
//
//     d(lambda)/dt = omega * sign(|s| - epsilon)   if lambda >  lambda_min
//                    gamma                         if lambda <= lambda_min
//     alpha        = zeta * lambda
//
// epsilon is the detection tube: while |s| stays inside it the gain comes
// down, which is what keeps it from being overestimated. Outside, it rises.
//
// Written by hand, not generated. Regenerating from HDL Coder overwrites all
// of this, and the generated version did not adapt: it compared signed s
// against the tube instead of |s|, so a surface far out on the negative side
// drove the gain the wrong way, and its integrator step truncated to zero.
//
// Scale
// -----
// The thesis constants are in model units while the control here works with
// the decoupling's normalised action, so lambda_rtl = lambda_model /
// 2^W_SHIFT, with W_SHIFT differing per channel (13 for converter 2, 18 for
// converter 1; see decoupling.v). That is why the gains come in as parameters
// and no thesis number is written in this file.
//
// The accumulator is En30 rather than En12 like the output. It has to be: the
// smallest step of all is converter 1's gamma, worth 0.000004 of an En12 LSB,
// which would truncate to zero. In En30 it is 16 and accumulates properly.
//
//   clk     Control loop clock, 250 kHz.
//   reset   Asynchronous, active high. Leaves lambda at lambda_0. The
//           subsystem also uses it to hold the law still while it is off, so
//           each start begins from the same known point.
//   s       Sliding surface, sfix32_En20.
//   lambda  Proportional gain, sfix32_En12.
//   alpha   Integral gain, sfix32_En12.

`timescale 1ns / 1ps

module adaptive_law #(
    // Defaults: converter 2 (supercapacitor), thesis channel 2, W_SHIFT = 13.
    // See control_subsystem.v.
    parameter signed [47:0] LAMBDA_0   = 48'sd2123366400,   // 16200 / 2^13, En30
    parameter signed [47:0] LAMBDA_MIN = 48'sd849346560,    //  6480 / 2^13, En30
    parameter signed [47:0] LAMBDA_MAX = 48'sd67947724800,  // 32 * lambda_0, En30
    parameter signed [47:0] STEP_OMEGA = 48'sd52429,        // omega * Ts, En30
    parameter signed [47:0] STEP_GAMMA = 48'sd524,          // gamma * Ts, En30
    parameter signed [31:0] EPSILON    = 32'sd2621,         // 0.0025, En20
    parameter signed [31:0] ZETA       = 32'sd20            // alpha = zeta * lambda
) (
    input  wire               clk       ,
    input  wire               reset     ,
    input  wire signed [31:0] s         ,
    output wire signed [31:0] lambda    ,
    output wire signed [31:0] alpha
);

  //--------------------------------------------------------------------
  // State
  //--------------------------------------------------------------------
  reg signed [47:0] lambda_acc = LAMBDA_0;  // En30

  //--------------------------------------------------------------------
  // |s| against the tube
  //--------------------------------------------------------------------
  // The most negative value is handled separately: negating it overflows back
  // to itself, so the furthest possible surface would read as inside the tube.
  // It does not occur in operation, but it is exactly the value you do not
  // want breaking the comparison the adaptation direction depends on.
  wire signed [31:0] abs_s = s[31] ? ((s == 32'sh80000000) ? 32'sh7FFFFFFF : -s)
                                   : s;

  wire outside = (abs_s > EPSILON);

  //--------------------------------------------------------------------
  // Law step
  //--------------------------------------------------------------------
  // Below the floor the law stops watching the tube and pushes up with gamma.
  // Without that branch the gain could settle at zero and the control would
  // switch itself off.
  wire signed [47:0] step = (lambda_acc > LAMBDA_MIN)
                          ? (outside ? STEP_OMEGA : -STEP_OMEGA)
                          : STEP_GAMMA;

  wire signed [48:0] next = {lambda_acc[47], lambda_acc} + {step[47], step};

  //--------------------------------------------------------------------
  // Integrator with limits
  //--------------------------------------------------------------------
  // The ceiling is not in the thesis. It is here because a surface stuck
  // outside the tube (a broken measurement, an impossible reference) grows
  // lambda without bound, and a huge gain saturates the duty cycle
  // permanently.
  always @(posedge clk or posedge reset) begin
    if (reset) begin
      lambda_acc <= LAMBDA_0;
    end else begin
      if (next > {1'b0, LAMBDA_MAX})      lambda_acc <= LAMBDA_MAX;
      else if (next < 49'sd0)             lambda_acc <= 48'sd0;
      else                                lambda_acc <= next[47:0];
    end
  end

  //--------------------------------------------------------------------
  // Outputs
  //--------------------------------------------------------------------
  // En30 to En12 is eighteen bits less.
  assign lambda = {{2{lambda_acc[47]}}, lambda_acc[47:18]};
  assign alpha  = lambda * ZETA;

endmodule
