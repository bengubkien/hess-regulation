/**
 * @file pi_voltage.v
 * @brief Outer supercapacitor voltage PI controller.
 * @ingroup control
 *
 * Parallel fixed-point PI (`Kp = 0.5`, `Ki*Ts = 3/2^24`) with integrator and
 * output saturation (`NB_*` / `NBF_*` parameters set widths and binary points).
 *
 * @param clk             Control loop clock (250 kHz).
 * @param reset_n         Asynchronous, active low. Clears the integrator.
 * @param v_sc_ref        Supercapacitor voltage reference, `sfix32_En20`.
 * @param v_sc            Measured supercapacitor voltage, `sfix32_En20`.
 * @param control_action  Current reference for the inner loop, `sfix32_En20`.
 */

`timescale 1 ns / 1 ns

module pi_voltage (
    input                clk,
    input                reset_n,
    input  signed [31:0] v_sc_ref,
    input  signed [31:0] v_sc,
    output signed [31:0] control_action
);

  //------------------------------------------------------------------
  // Fixed-point parameters
  //------------------------------------------------------------------
  // Widths and binary point positions for signals and coefficients.
  localparam NB_INPUT = 32;  // input width
  localparam NBF_INPUT = 20;  // input/output fractional bits
  localparam NB_K = 25;  // gain constant width
  localparam NBF_K = 24;  // gain constant fractional bits
  localparam NB_OUTPUT = 32;  // output width
  localparam NBF_OUTPUT = 20;  // output fractional bits

  // Derived parameters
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
  // Controller coefficients
  //------------------------------------------------------------------
  assign kp_i  = 25'h0800000;  // Kp = 0.5 in sfix25_En24 (8388608 = 0.5*2^24)
  assign ki_ts = 25'h0000003;  // Ki*Ts = 3/2^24 -> Ki = 0.0447 at Ts = 4 us (design: 0.05)

  //------------------------------------------------------------------
  // Controller logic
  //------------------------------------------------------------------

  // 1. Control error.

  assign error = v_sc_ref - v_sc;  //33,20

  // 2. Proportional term.
  assign kp_mul = error * kp_i;  //33,20 * 25,24 = 58,44

  // 3. Term to integrate.
  assign ki_ts_mul = error * ki_ts;  //33,20 * 25,24 = 58,44

  // 4. Add the current term to the integrator.
  assign discrete_time_integrator = discrete_time_integrator_reg + ki_ts_mul;


  // 5. Anti-windup saturation on the integrator.
  assign discrete_time_integrator_sat = (~|discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]||&discrete_time_integrator[NB_ADD-1 -:NB_SAT_OUTPUT]) ? 
      discrete_time_integrator[(NBF_ADD-1) + NBI_MUL -:NB_MUL] : 
      (discrete_time_integrator[NB_ADD-1]) ? 58'b11_1111_1111_1110_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000 : 58'b00_0000_0000_0010_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000_0000;

  // 6. Sum the proportional and the saturated integral terms.
  assign D = kp_mul + discrete_time_integrator_sat;

  // 7. Saturate and convert to the output format.
  assign control_action = (~reset_n) ? {NB_OUTPUT{1'b0}} : (~|D[NB_ADD - 1 -: NB_SAT_OUTPUT]||&D[NB_ADD - 1-: NB_SAT_OUTPUT]) ? D[(NBF_ADD-1) + NBI_OUTPUT -:NB_OUTPUT] :
    (D[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};


  // 8. Integrator register, the z^-1 delay.
  always @(posedge clk or negedge reset_n) begin : Discrete_Time_Integrator_reg_process
    if (~reset_n) begin
      discrete_time_integrator_reg <= {NB_MUL{1'b0}};
    end else begin
      discrete_time_integrator_reg <= discrete_time_integrator_sat;
    end
  end

endmodule
