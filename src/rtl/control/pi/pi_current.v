// PI controller for a current loop, the inner loop of the cascade:
//
//   out[n] = Kp * error[n] + Ki * sum(error[k] * Ts)
//
// Forces the measured current to follow its reference, which normally comes
// from an outer voltage loop. The output is the feedback part of the duty
// cycle, summed with the feedforward part downstream.
//
// Fixed-point with saturation on both the integrator and the output.
//
//   clk                 Clock.
//   reset_n             Synchronous, active low. Clears the integrator.
//   integral_action_en  1 enables the integral action.
//   current_ref         Current reference, sfix32_En20.
//   current             Measured current, sfix32_En20.
//   control_action      Feedback duty component, sfix21_En20.

`timescale 1 ns / 1 ns

module pi_current (
    input                clk,
    input                reset_n,
    input                integral_action_en,
    input  signed [31:0] current_ref,
    input  signed [31:0] current,
    output signed [20:0] control_action
);

  //------------------------------------------------------------------
  // Fixed-point parameters. See pi_voltage.v.
  //------------------------------------------------------------------
  localparam NB_INPUT = 32;
  localparam NBF_INPUT = 20;
  localparam NB_OUTPUT = 21;
  localparam NBF_OUTPUT = 20;
  localparam NB_K = 25;
  localparam NBF_K = 24;

  localparam NB_ERROR = NB_INPUT + 1;
  localparam NBF_ERROR = NBF_INPUT;
  localparam NB_MUL = NB_ERROR + NB_K;
  localparam NBF_MUL = NBF_ERROR + NBF_K;
  localparam NBI_MUL = NB_MUL - NBF_MUL;
  localparam NB_ADD = NB_MUL + 1;
  localparam NBF_ADD = NBF_MUL;
  localparam NBI_ADD = NB_ADD - NBF_ADD;
  localparam NB_SAT_INTEGRATOR = NBI_ADD - NBI_MUL;
  localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;
  localparam NB_SAT_OUTPUT = (NBI_ADD) - (NBI_OUTPUT);

  //------------------------------------------------------------------
  // Internal signals
  //------------------------------------------------------------------
  wire signed [NB_ERROR-1:0] error;  // Error, reference minus measurement.
  wire signed [NB_K-1:0] kp_i;  // proportional gain
  wire signed [NB_K-1:0] ki_ts;  // discrete integral gain, Ki * Ts
  wire signed [NB_MUL-1:0] kp_mul;  // Proportional term, Kp * error.
  wire signed [NB_MUL-1:0] ki_ts_mul;  // Term to integrate, Ki * Ts * error.
  wire signed [NB_ADD-1:0] discrete_time_integrator;  // integrator adder output
  wire signed [NB_MUL-1:0] discrete_time_integrator_sat;  // integrator output after anti-windup
  reg signed [NB_MUL-1:0] discrete_time_integrator_reg;  // integrator register, z^-1
  wire signed [NB_ADD-1:0] D;  // PI output before the final saturation.

  //------------------------------------------------------------------
  // PI coefficients
  //------------------------------------------------------------------ 
  // Gains precomputed in sfix25_En24 (Q1.24).
  assign kp_i = 25'h00DD2F1;  // Kp = 0.027
  assign ki_ts = (integral_action_en) ? 25'h0001366 : 25'b0; // Ki*Ts = 4966 / 2^24 -> Ki = 37 at Ts = 4 us
  
  //------------------------------------------------------------------
  // Controller logic
  //------------------------------------------------------------------

  // 1. Control error. 
  assign error = current_ref - current;

  // 2. Proportional term.
  assign kp_mul = error * kp_i;

  // 3. Term to integrate.
  assign ki_ts_mul = error * ki_ts;

  // 4. Integrator with anti-windup.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul; //58,44 + 58,44 = 59,44

  assign discrete_time_integrator_sat = (~|discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]||&discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] :
      (discrete_time_integrator[NB_ADD-1]) ? 58'b11_1111_1111_1110_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000 : 58'b00_0000_0000_0010_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000; // saturation limits

  // 5. Sum the proportional and integral terms.
  assign D = kp_mul + discrete_time_integrator_sat;

  // 6. Saturate and convert to the output format.
  assign control_action = (~reset_n) ? {NB_OUTPUT{1'b0}} : (~|D[NB_ADD - 1 -: NB_SAT_OUTPUT]||&D[NB_ADD - 1-: NB_SAT_OUTPUT]) ? D[(NBF_ADD-1) + 2 -:NB_OUTPUT] :
    (D[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};//! saturacion y truncamiento

  // 7. Integrator register, the z^-1 delay.
  always @(posedge clk or negedge reset_n) begin : Discrete_Time_Integrator_reg_process
    if (~reset_n) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule
