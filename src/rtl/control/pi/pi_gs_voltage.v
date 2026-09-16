// PI voltage controller with gain scheduling.
//
// Same structure as pi_voltage, except Kp and Ki are not fixed: they are
// computed from the inductor current, which stands in for the operating point.
//
//   gain_scheduling_en = 1  Kp and Ki come from the proportional_gain and
//                           integral_gain submodules.
//   gain_scheduling_en = 0  Fixed gains, tuned for one operating point.
//
// Fixed-point, parallel PI, with anti-windup saturation on the integrator and
// on the output.
//
//   clk                 Clock.
//   reset_n             Synchronous, active low. Clears the integrator.
//   gain_scheduling_en  1 schedules the gains, 0 uses the fixed ones.
//   v_bus_ref           Bus voltage reference, sfix32_En20.
//   v_bus               Measured bus voltage, sfix32_En20.
//   i_sc                Inductor current, the scheduling variable, sfix32_En20.
//   control_action      Current reference for the inner loop, sfix32_En20.

`timescale 1 ns / 1 ns

module pi_gs_voltage (
    input                clk,
    input                reset_n,
    input                gain_scheduling_en,
    input  signed [31:0] v_bus_ref,
    input  signed [31:0] v_bus,
    input  signed [31:0] i_sc,
    output signed [31:0] control_action
);

  //------------------------------------------------------------------
  // Fixed-point parameters. See pi_voltage.v.
  //------------------------------------------------------------------
  localparam NB_INPUT = 32;
  localparam NBF_INPUT = 20;
  localparam NB_OUTPUT = 32;
  localparam NBF_OUTPUT = 20;
  localparam NB_TS = 25;
  localparam NBF_TS = 24;

  localparam NB_ERROR = NB_INPUT + 1;
  localparam NBF_ERROR = NBF_INPUT;
  localparam NB_MUL = NB_ERROR + NB_TS;
  localparam NBF_MUL = NBF_ERROR + NBF_TS;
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
  wire signed [31:0] Kp_out;  // Kp from the scheduling module.
  wire signed [31:0] Ki_out;  // Ki from the scheduling module.
  wire signed [31:0] Kp_fixed;  // fixed Kp, for the non-scheduled mode
  wire signed [31:0] Ki_fixed;  // fixed Ki, for the non-scheduled mode
  wire signed [24:0] Ts;  // Sampling period.
  wire signed [64:0] kp_mul;  // Kp * error, before saturation.
  wire signed [57:0] kp_mul_sat;  // Kp * error (saturado).
  wire signed [64:0] ki_mul;  // Ki * error.
  wire signed [89:0] ki_ts_mul;  // Ki * Ts * error, before saturation.
  wire signed [57:0] ki_ts_mul_sat;  // Ki * Ts * error (saturado).
  wire signed [58:0] discrete_time_integrator;  // integrator adder output
  wire signed [57:0] discrete_time_integrator_sat;  // integrator output after anti-windup
  reg signed [57:0] discrete_time_integrator_reg;  // integrator register, z^-1
  wire signed [58:0] pi;  // PI output before the final saturation.

  //------------------------------------------------------------------
  // Gain scheduling submodules
  //------------------------------------------------------------------

  proportional_gain PROPORTIONAL_GAIN_INST(
      .inductor_current(i_sc), .proportional_gain(Kp_out)
  ); integral_gain INTEGRAL_GAIN_INST(
      .inductor_current(i_sc), .integral_gain(Ki_out)
  );

  //------------------------------------------------------------------
  // Fixed gains and sampling period
  //------------------------------------------------------------------
  assign Kp_fixed = 32'h175C29;  // Kp = 1.46 in sfix32_En20
  assign Ki_fixed = 32'h6300000;  // Ki = 99 in sfix32_En20
  assign Ts = 25'h0000043;  // Ts = 4e-6 in sfix25_En24 (67/2^24 = 3.9935e-6)

  //------------------------------------------------------------------
  // Controller logic
  //------------------------------------------------------------------
  // 1. Control error.

  assign error = v_bus_ref - v_bus;  //33,20

  // 2. Proportional term, with Kp chosen by the mode.
  assign kp_mul = (gain_scheduling_en) ? error * Kp_out : error * Kp_fixed;
  // Saturate and reformat the proportional term.
  assign kp_mul_sat = (~|kp_mul[65 - 1 -: 1]||&kp_mul[65 - 1 -: 1]) ? {kp_mul[(40-1) + 14 -:54],{4{1'b0}}} :
    (kp_mul[65-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};

  // 3. Integral term, with Ki chosen by the mode.
  assign ki_mul = (gain_scheduling_en) ? error * Ki_out : error * Ki_fixed;
  assign ki_ts_mul = Ts * ki_mul;
  // Saturate and reformat the integral term.
  assign ki_ts_mul_sat = (~|ki_ts_mul[90 - 1 -: 12]||&ki_ts_mul[90 - 1 -: 12]) ? {ki_ts_mul[(64-1) + 14 -:58]} :
    (ki_ts_mul[90-1]) ? {{1'b1},{58-1{1'b0}}} : {{1'b0},{58-1{1'b1}}};

  // 4. Integrator with anti-windup.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul_sat;

  assign discrete_time_integrator_sat = ( discrete_time_integrator <= {{9{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}} || discrete_time_integrator >= {{9{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} ) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : // saturacion y truncamiento
      (discrete_time_integrator[NB_ADD-1]) ? {{8{1'b1}},{1'b1},{5{1'b0}},{44{1'b0}}} : {{8{1'b0}},{1'b1},{5{1'b0}},{44{1'b0}}};

  // 5. Sum the proportional and integral terms.
  assign pi = kp_mul_sat + discrete_time_integrator_sat;

  // 6. Final output saturation.
  assign control_action = (reset_n == 1'b0) ? {{NB_OUTPUT{1'b0}}} : ( pi <= {{10{1'b0}},{1'b1},{5{1'b0}},{43{1'b0}}} || pi >= {{10{1'b1}},{1'b1},{5{1'b0}},{43{1'b0}}} ) ? pi[(NBF_ADD-1) +  NBI_OUTPUT -:NB_OUTPUT] :
    (pi[59 - 1]) ? {{8{1'b1}},{{5{1'b0}}},{19{1'b0}}} : {{7{1'b0}},{1'b1},{5{1'b0}},{19{1'b0}}};//! saturacion y truncamiento

  // 7. Integrator register, the z^-1 delay.
  always @(posedge clk or negedge reset_n) begin : Discrete_Time_Integrator_reg_process
    if (reset_n == 1'b0) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule

