// Control subsystem: both converter loops, and the duty cycles they produce.
//
// Each converter has an outer voltage loop feeding a current reference to an
// inner current loop, plus a feedforward term. control_config[0] picks whether
// the duty comes from the PI chain or from the super-twisting controller; both
// are always elaborated. See README.md for the full control_config map.
//
// Numbering crosses between the thesis and the board, which is worth keeping
// straight:
//
//   thesis channel 1 = s_bat -> converter 2 (battery)        -> d_2
//   thesis channel 2 = s_sc  -> converter 1 (supercapacitor) -> d_1
//
// Super-twisting gains (sfix32_En12)
// ----------------------------------
// The gains arrive on the lambda_* and alpha_* ports from registers 0x20-0x23,
// so they can be tuned without recompiling. What follows is where each set
// came from, which the register cannot record on its own.
//
// Without decoupling, on the pure-current surface: alpha sets how long z takes
// to reach the equilibrium duty, 0.5/(alpha*Ts). lambda carries the transient
// and also carries ADC noise into the duty, so steady-state error is roughly
// proportional to it.
//
// Bench measurements (2026-09-15) put the filtered current ripple at
// 0.0018*alpha + 4.6*lambda^1.5 amps, so alpha dominates. Power-up defaults
// are alpha = 2, lambda = 0.01, set in uart_rx_decoder.v.
//
// WITH decoupling (control_config[10]) a different set is needed: the
// published values divided by the 2^W_SHIFT of decoupling.v.
//
//   channel 1, battery = converter 2 : lambda 32'h0000A60  alpha 32'h00067C2
//   channel 2, bus/SC  = converter 1 : lambda 32'h0001FA4  alpha 32'h00278D0
//
// The two sets are not interchangeable and no single factor converts between
// them: the ratio came out 0.71 on one channel and 1.35 on the other. That is
// why bit 10 cannot bring its own gains and they have to be written.
//
// Two caveats. The decoupled set was validated before the stc.v integrator fix,
// when alpha did nothing, so that bench measured lambda and the decoupling and
// not the pair; re-run it before trusting those numbers. And the undecoupled
// set applies to the pure-current surface only, since the cross surfaces
// change the scale of s and therefore the effective gain.

`timescale 1ns / 1ps

module control_subsystem (
    // --- Clock and configuration ---
    input        clk,
    input        reset_n,
    input [15:0] control_config,

    // --- PWM switches, unsynchronised (SW[1:0]) ---
    // Bit 0 is converter 1 (supercapacitor, d_1), bit 1 converter 2 (battery,
    // d_2). They arrive raw and are synchronised to the loop domain below.
    input [ 1:0] pwm_enable,

    // --- Super-twisting gains (registers 0x20-0x23, sfix32_En12) ---
    input signed [31:0] lambda_sc,
    input signed [31:0] alpha_sc,
    input signed [31:0] lambda_bat,
    input signed [31:0] alpha_bat,

    // --- Measurements ---
    input signed [31:0] i_sc,
    input signed [31:0] i_bat,
    input signed [31:0] v_sc,
    input signed [31:0] v_bat,
    input signed [31:0] v_bus,

    // --- References ---
    input signed [31:0] i_sc_ref,
    input signed [31:0] i_bat_ref,
    input signed [31:0] v_sc_ref,
    input signed [31:0] v_bus_ref,

    // --- Outputs ---
    // Registered, not combinational. See the block at the end of the file.
    output reg [11:0] d_1 = 12'b0,
    output reg [11:0] d_2 = 12'b0,

    // --- For the display ---
    output signed [31:0] isc_ref_display,
    output signed [31:0] ibat_ref_display,

    // --- Gains actually in use (registers 0x24-0x27) ---
    // The adaptive law's if it is on, the 0x20-0x23 registers' if not. The
    // host reads these to plot how the gain evolves, which cannot be
    // reconstructed from outside.
    output signed [31:0] lambda_sc_live,
    output signed [31:0] alpha_sc_live,
    output signed [31:0] lambda_bat_live,
    output signed [31:0] alpha_bat_live,

    // Sliding surfaces, sfix32_En20, for telemetry. Which one this is depends
    // on control_config[8]/[9], and with the adaptive law on it also decides
    // where the gains go, so it cannot be reconstructed from outside.
    //
    // Numbered by the board: s_1 belongs to converter 1 and is called w_s2
    // inside this file. See the header on the crossed numbering.
    output signed [31:0] s_1_live,
    output signed [31:0] s_2_live
);

  //----------- Internal wires -----------
  wire signed [31:0] I_sc_ref_pi;
  wire signed [31:0] Isc_ref_input_pi;
  wire signed [31:0] I_bat_ref_pi;
  wire signed [31:0] Ibat_ref_input_pi;
  wire signed [20:0] w_D_feedback1_pi;
  wire signed [20:0] w_D_feedback2_pi;
  wire signed [20:0] w_D_feedback1;
  wire signed [20:0] w_D_feedback2;
  wire signed [11:0] w_D_feedforward1;
  wire signed [11:0] w_D_feedforward2;

  //----------- Controller selection -----------
  //
  // Both branches are always elaborated; control_config[0] picks which one
  // drives the duty cycle. Two consequences:
  //
  //   1. s_bat/s_sc take the external references directly and do not go
  //      through the cascade mux, so control_config[1] and [2] mean nothing
  //      in STC mode.
  //   2. Switching between PI and STC is not bumpless: it resets one
  //      integrator and releases the other from zero while still switching.
  //      Only the operator and the PWM switches prevent that today.
  //
  // If area ever needs cutting, the switch worth adding goes on the decoupling
  // (~11600 cells, its two dividers) or the feedforward (~2900), not here.
  wire stc_en;

  assign stc_en = control_config[0];

  //----------- PWM switch synchronisation -----------
  //
  // The switches are mechanical and unrelated to this clock, so they go
  // through two flip-flops. It matters more than usual because asynchronous
  // resets come off them: raw, the reset release would land anywhere in the
  // loop cycle and there is no meeting recovery/removal against a finger.
  reg [1:0] pwm_en_meta = 2'b0;
  reg [1:0] pwm_en_sync = 2'b0;

  always @(posedge clk) begin
    if (~reset_n) begin
      pwm_en_meta <= 2'b0;
      pwm_en_sync <= 2'b0;
    end else begin
      pwm_en_meta <= pwm_enable  ;
      pwm_en_sync <= pwm_en_meta ;
    end
  end

  // One per converter, numbered by the board: 1 drives d_1 (supercapacitor),
  // 2 drives d_2 (battery).
  wire stage_1_on = pwm_en_sync[0];
  wire stage_2_on = pwm_en_sync[1];

  //----------- Reference selection -----------

  // Each bit picks between cascade (the voltage PI generates the reference)
  // and direct current (the operator sets it from the host).
  assign Isc_ref_input_pi  = (control_config[1]) ? I_sc_ref_pi : i_sc_ref;
  assign Ibat_ref_input_pi = (control_config[2]) ? I_bat_ref_pi : i_bat_ref;

  assign isc_ref_display  = Isc_ref_input_pi;
  assign ibat_ref_display = Ibat_ref_input_pi;

  //====================================================================
  // PI controllers
  //====================================================================

  // Bus voltage loop: generates the current reference for converter 1.
  pi_gs_voltage PI_V_BUS_INST (
      .clk               (clk),
      .reset_n           (control_config[1] & ~stc_en & stage_1_on),
      .gain_scheduling_en(control_config[7]),
      .v_bus_ref         (v_bus_ref),
      .v_bus             (v_bus),
      .i_sc              (i_sc),
      .control_action    (I_sc_ref_pi)
  );

  // Converter 1 current loop.
  pi_current PI_I_SC_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en & stage_1_on),
      .integral_action_en(1'b1),
      .current_ref(Isc_ref_input_pi),
      .current(i_sc),
      .control_action(w_D_feedback1_pi)
  );

  // Supercapacitor voltage loop: generates the current reference for converter 2.
  pi_voltage PI_V_SC_INST (
      .clk           (clk),
      .reset_n       (control_config[2] & ~stc_en & stage_2_on),
      .v_sc_ref      (v_sc_ref),
      .v_sc          (v_sc),
      .control_action(I_bat_ref_pi)
  );

  // Converter 2 current loop.
  pi_current PI_I_BAT_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en & stage_2_on),
      .integral_action_en(1'b1),
      .current_ref(Ibat_ref_input_pi),
      .current(i_bat),
      .control_action(w_D_feedback2_pi)
  );

  //====================================================================
  // Super-twisting controllers
  //====================================================================

  wire signed [31:0] w_s1;
  wire signed [31:0] w_s2;
  wire signed [31:0] w_s1_cross;
  wire signed [31:0] w_s2_cross;
  wire signed [31:0] w_s1_curr;
  wire signed [31:0] w_s2_curr;
  wire signed [20:0] w_D_feedback1_stc;
  wire signed [20:0] w_D_feedback2_stc;
  wire               stc_reset;

  // Reset when the system is in reset or the STC is not selected. The PWM
  // switch is deliberately not here: each controller depends on its own
  // converter's switch, so it is added per instance below.
  assign stc_reset = ~reset_n | ~stc_en;

  //----------------------------------------------------------------
  // Sliding surfaces
  //----------------------------------------------------------------
  // Both forms are computed always and selected with a mux. They are
  // combinational and cheap, and an enable inside each module would cost the
  // same while splitting the surface expression across two places.
  //
  // control_config[8] and [9] choose, and both are zero at power-up, so the
  // starting state is pure current: each converter follows its reference and
  // nothing more. The cross surfaces have to be asked for.
  //
  // Changing surface while the stage is switching is not bumpless: the surface
  // jumps and the STC integrator keeps the state that belonged to the other
  // one. The interlock that prevents it lives in the host, not here.

  s_bat SURFACE_BAT_CROSS_INST (
      .i_bat(i_bat),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref(v_sc_ref),
      .v_sc(v_sc),
      .s_bat(w_s1_cross)
  );

  s_sc SURFACE_SC_CROSS_INST (
      .v_bus(v_bus),
      .v_bus_ref(v_bus_ref),
      .i_sc_ref(i_sc_ref),
      .i_sc(i_sc),
      .s_sc(w_s2_cross)
  );

  s_current SURFACE_BAT_CURR_INST (
      .i    (i_bat),
      .i_ref(i_bat_ref),
      .s    (w_s1_curr)
  );

  s_current SURFACE_SC_CURR_INST (
      .i    (i_sc),
      .i_ref(i_sc_ref),
      .s    (w_s2_curr)
  );

  assign w_s1 = (control_config[9]) ? w_s1_cross : w_s1_curr;
  assign w_s2 = (control_config[8]) ? w_s2_cross : w_s2_curr;

  //----------------------------------------------------------------
  // Adaptive gain law
  //----------------------------------------------------------------
  // control_config[4] for converter 1 and [5] for 2. With the bit at zero the
  // law is held in reset and the gains come from registers 0x20-0x23; with it
  // set, the law takes over and always starts from lambda_0 rather than from
  // wherever it was left.
  //
  // The constants are the simulation model's divided by each channel's
  // 2^W_SHIFT, like the fixed gains. Cross-check: lambda_0 scaled this way
  // equals the fixed decoupled gains exactly, 8100 and 2656 in En12. Change
  // one without the other and tb_adaptive_law catches it.
  //
  // Decoupling is not required here. With the published gains the law only
  // makes sense decoupled, but the interlock lives in the host so the board
  // stays operable from a terminal.
  wire signed [31:0] lambda_ad_sc , alpha_ad_sc ;
  wire signed [31:0] lambda_ad_bat, alpha_ad_bat;

  wire adaptive_sc_on  = control_config[4];
  wire adaptive_bat_on = control_config[5];

  adaptive_law #(
      .LAMBDA_0  (48'sd2123366400  ),  // 16200 / 2^13
      .LAMBDA_MIN(48'sd849346560   ),  //  6480 / 2^13
      .LAMBDA_MAX(48'sd67947724800 ),  // 32 * lambda_0
      .STEP_OMEGA(48'sd52429       ),  //   1e5 / 2^13 * Ts
      .STEP_GAMMA(48'sd524         ),  //   1e3 / 2^13 * Ts
      .EPSILON   (32'sd2621        ),  // 0.0025 in En20
      .ZETA      (32'sd20          )
  ) ADAPTIVE_SC_INST (
      .clk       (clk                       ),
      .reset     (stc_reset | ~adaptive_sc_on | ~stage_1_on),
      .s         (w_s2                      ),
      .lambda    (lambda_ad_sc              ),
      .alpha     (alpha_ad_sc               )
  );

  adaptive_law #(
      .LAMBDA_0  (48'sd696320000   ),  // 170000 / 2^18
      .LAMBDA_MIN(48'sd69632000    ),  //  17000 / 2^18
      .LAMBDA_MAX(48'sd22282240000 ),  // 32 * lambda_0
      .STEP_OMEGA(48'sd49152       ),  //    3e6 / 2^18 * Ts
      .STEP_GAMMA(48'sd16          ),  //    1e3 / 2^18 * Ts
      .EPSILON   (32'sd104858      ),  // 0.1 in En20
      .ZETA      (32'sd10          )
  ) ADAPTIVE_BAT_INST (
      .clk       (clk                         ),
      .reset     (stc_reset | ~adaptive_bat_on | ~stage_2_on),
      .s         (w_s1                        ),
      .lambda    (lambda_ad_bat               ),
      .alpha     (alpha_ad_bat                )
  );

  // What each controller sees: the law's gains if it is on, the registers'
  // if not.
  wire signed [31:0] lambda_sc_eff  = adaptive_sc_on  ? lambda_ad_sc  : lambda_sc ;
  wire signed [31:0] alpha_sc_eff   = adaptive_sc_on  ? alpha_ad_sc   : alpha_sc  ;
  wire signed [31:0] lambda_bat_eff = adaptive_bat_on ? lambda_ad_bat : lambda_bat;
  wire signed [31:0] alpha_bat_eff  = adaptive_bat_on ? alpha_ad_bat  : alpha_bat ;

  // Each controller is held in reset while its converter's switch is open.
  // Without that, the integrator starts as soon as the architecture is
  // selected and winds up against an error it cannot act on: with the supply
  // still off the current is zero, s = -i_ref, and z reaches its -2.0 limit in
  // about 20 ms. Closing the switch then finds the duty pinned at the 90 %
  // clamp, needing another 25 ms of saturation to unwind with the stage live.
  //
  // Tying the reset to the switch means the controller leaves zero exactly
  // when it can start acting, and zero duty is the safe start for a boost.
  //
  // It is per converter because the switches are independent and starting one
  // alone is normal. The exception is decoupling, which mixes both channels:
  // with one stage open its action enters the other's inverse as zero.
  stc STC_SC_INST (
      .clk(clk),
      .reset(stc_reset | ~stage_1_on),
      .s(w_s2),
      .alpha(alpha_sc_eff),
      .lambda(lambda_sc_eff),
      .u(w_D_feedback1_stc)
  );

  stc STC_BAT_INST (
      .clk(clk),
      .reset(stc_reset | ~stage_2_on),
      .s(w_s1),
      .alpha(alpha_bat_eff),
      .lambda(lambda_bat_eff),
      .u(w_D_feedback2_stc)
  );

  //----------------------------------------------------------------
  // Diffeomorphic decoupling
  //----------------------------------------------------------------
  // With control_config[10] the STC output is read as the action in the
  // surface-derivative space (the model's w) and divided by the plant input
  // gain to get a duty cycle. Without it, the output is used directly.
  //
  // The crossed numbering from the header applies here: w_1 takes the battery
  // STC's output and its u_1 returns to the d_2 path.
  //
  // The STC gains must match the mode. See the header.
  wire signed [20:0] w_D_dec_bat;
  wire signed [20:0] w_D_dec_sc;
  wire        [ 1:0] w_dec_clamped;

  decoupling DECOUPLING_INST (
      .w_1    (w_D_feedback2_stc),  // thesis channel 1: battery
      .w_2    (w_D_feedback1_stc),  // thesis channel 2: bus
      .i_bat  (i_bat            ),
      .i_sc   (i_sc             ),
      .v_bus  (v_bus            ),
      .u_1    (w_D_dec_bat      ),
      .u_2    (w_D_dec_sc       ),
      .clamped(w_dec_clamped    )
  );

  wire signed [20:0] w_D_stc1 = (control_config[10]) ? w_D_dec_sc
                                                     : w_D_feedback1_stc;
  wire signed [20:0] w_D_stc2 = (control_config[10]) ? w_D_dec_bat
                                                     : w_D_feedback2_stc;

  // Controller select
  assign w_D_feedback1 = (stc_en) ? w_D_stc1 : w_D_feedback1_pi;
  assign w_D_feedback2 = (stc_en) ? w_D_stc2 : w_D_feedback2_pi;

  assign lambda_sc_live  = lambda_sc_eff ;
  assign alpha_sc_live   = alpha_sc_eff  ;
  assign lambda_bat_live = lambda_bat_eff;
  assign alpha_bat_live  = alpha_bat_eff ;

  assign s_1_live = w_s2;  // converter 1, supercapacitor -> d_1
  assign s_2_live = w_s1;  // converter 2, battery         -> d_2

  //====================================================================
  // Output assembly
  //====================================================================

  // Feedforward for both converters.
  feedforward_voltage FF_V_SC_INST (
      .v_sc          (v_sc),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_config[3]),
      .control_action(w_D_feedforward1)
  );
  feedforward_voltage FF_V_BUS_INST (
      .v_sc          (v_bat),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_config[3]),
      .control_action(w_D_feedforward2)
  );

  // Sum to build the final duty cycle.
  wire [11:0] w_d_1;
  wire [11:0] w_d_2;

  duty_cycle_calculator D_1_INST (
      .duty_cycle_ff(w_D_feedforward1),
      .duty_cycle_fb(w_D_feedback1),
      .duty_cycle_final(w_d_1)
  );
  duty_cycle_calculator D_2_INST (
      .duty_cycle_ff(w_D_feedforward2),
      .duty_cycle_fb(w_D_feedback2),
      .duty_cycle_final(w_d_2)
  );

  //----------------------------------------------------------------------
  // Duty cycle output register
  //----------------------------------------------------------------------
  // Everything between the filters and these two outputs is combinational:
  // the surfaces, the square root, the super-twisting and the decoupling. That
  // chain takes about 1421 ns to settle, against a 4000 ns loop period.
  //
  // The length is not the problem; where it ended was. pwm_generator compares
  // the duty against its counter combinationally, so during those 1421 ns the
  // twelve bits arrive at different moments and the number passes through
  // values that are neither the old nor the new one. This register holds it
  // still for the whole period, and turns the chain into a register-to-register
  // path the timing analyser checks on its own.
  //
  // Costs one loop cycle of delay, 4 us. Zero on reset, the safe duty.
  always @(posedge clk) begin
    if (~reset_n) begin
      d_1 <= 12'b0;
      d_2 <= 12'b0;
    end else begin
      d_1 <= w_d_1;
      d_2 <= w_d_2;
    end
  end

endmodule
