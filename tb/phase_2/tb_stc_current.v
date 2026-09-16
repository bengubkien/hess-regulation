// Measures how well the current follows its reference, and with how much
// noise, while sweeping the super-twisting gains.
//
// This is not the full-system bench. It models one converter against a stiff
// bus, which is the commissioning situation: the battery converter feeding a
// 48 V supply that does not move. The subsystem bench is no use for this,
// because there the bus is held up by the converters themselves and with
// pure-current surfaces nobody regulates it.
//
// The plant is the battery branch model:
//
//     di/dt = (v_bat - (1 - d) * v_bus) / L
//
// with v_bat = 24 V, v_bus = 48 V fixed and L = 200 uH. Equilibrium is at
// d = 0.5, comfortably away from both PWM limits, so if the duty ends up
// pinned at a limit that is the control and not the operating point.
//
// The sweep is a grid of lambda against alpha, varied separately. Tying alpha
// to 20*lambda (the thesis relation with epsilon = 10) leaves one variable and
// no way to tell what each gain does. With them separate:
//
//   lambda sets the steady-state error, which is what this bench measures. It
//          rises quickly: 0.05 gives 1.7 mA and 0.5 gives 183 mA.
//   alpha  sets how long z takes to reach the equilibrium duty,
//          0.5/(alpha*Ts) cycles, and barely touches the steady-state error.
//          That is why the grid columns come out nearly equal: it is the
//          expected result, not a sweep measuring nothing.
//
// The criterion below looks at both error and duty saturation. A point with no
// saturation but a huge error is not smooth control, it is control that is not
// controlling.
//
// Reported per point:
//   - mean steady-state current error, in amps;
//   - percentage of samples with the duty pinned at a limit;
//   - limit-to-limit jumps between consecutive samples, a direct measure of
//     chattering.

`timescale 1ns / 1ps

module tb_stc_current;

  //--------------------------------------------------------------------
  // Parameters
  //--------------------------------------------------------------------
  localparam CLK_PERIOD = 4000;  // 4 us, the loop period

  localparam signed [63:0] ONE_Q20     = 64'sd1048576;
  localparam signed [63:0] TS_OVER_L   = 64'sd20972;   // (4us / 200uH) << 20
  localparam signed [63:0] V_BAT_Q20   = 24 * ONE_Q20;
  localparam signed [63:0] V_BUS_Q20   = 48 * ONE_Q20;

  // The integrator has to ramp on its own to d = 0.5, which takes
  // 0.5/(alpha*Ts) cycles: 2500 at alpha = 50, 1250 at 100, 625 at 200.
  // 7500 ticks (30 ms) leaves a factor of three over the slowest point in the
  // grid. Anything much shorter only covers alpha = 50 and above, which is
  // where the huge errors at small alpha came from.
  localparam integer SETTLE_TICKS  = 7500;  // 30 ms to reach steady state
  localparam integer MEASURE_TICKS = 1250;  // 5 ms of measurement

  // Test current limit. A real converter has protection and an inductor that
  // saturates; without a limit here the current ramps without end when the
  // control sticks at a rail, overflowing the 32-bit measurement
  // and wraps back with the sign flipped, which is an artefact of the bench
  // and not something that happens on the bench top.
  localparam signed [63:0] I_LIMIT_Q20 = 20 * ONE_Q20;  // +/- 20 A

  // Mean error above which a point does not count as control, even if the
  // duty cycle never touches a rail.
  localparam real ERR_LIMIT_A = 0.25;

  localparam [11:0] D_RAIL_HI = 12'd3686;   // the PWM 90 % limit
  localparam [11:0] D_RAIL_LO = 12'd0;

  //--------------------------------------------------------------------
  // Signals
  //--------------------------------------------------------------------
  reg                clk;
  reg                stc_reset;      // active high, as stc.v wants
  reg  signed [31:0] i_ref;
  reg  signed [31:0] lambda;
  reg  signed [31:0] alpha;

  wire signed [31:0] s;
  wire signed [20:0] u;
  wire        [11:0] d;

  reg  signed [63:0] i_q20;
  reg  signed [31:0] i_meas;

  //--------------------------------------------------------------------
  // DUT: surface, controller and duty cycle assembly
  //--------------------------------------------------------------------
  s_current SURFACE_INST (
      .i    (i_meas),
      .i_ref(i_ref),
      .s    (s)
  );

  stc STC_INST (
      .clk       (clk),
      .reset     (stc_reset),
      .s         (s),
      .alpha     (alpha),
      .lambda    (lambda),
      .u         (u)
  );

  // Test feedforward. The value is what feedforward_voltage would give at
  // this operating point: d = 1 - v_bat/v_bus =
  // 1 - 24/48 = 0.5, that is 2048 in ufix12_En12.
  //
  // It used to be fixed at 2048, a crutch that hid the real state of the
  // controller: with the integral term not integrating, the equilibrium duty
  // had to come from this
  // constant and not the control. The sweep reported small errors from a
  // super-twisting that was really the proportional law alone, and alpha,
  // swept as 20*lambda, changed nothing.
  //
  // With FF_DUTY at 0 the control has to reach the equilibrium duty on its
  // operating point, which is the honest test of the algorithm: there alpha
  // sets the
  // ramp time, 0.5/(alpha*Ts), and SETTLE_TICKS has to leave margin
  // for that number. That is why the grid stops at alpha = 50.
  localparam [11:0] FF_DUTY = 12'd0;

  duty_cycle_calculator DUTY_INST (
      .duty_cycle_ff   (FF_DUTY),
      .duty_cycle_fb   (u),
      .duty_cycle_final(d)
  );

  //--------------------------------------------------------------------
  // Plant: an inductor against a stiff bus
  //--------------------------------------------------------------------
  reg signed [63:0] d_q20, om_d_q20, temp;

  always @(posedge clk) begin
    if (stc_reset) begin
      i_q20  <= 64'sd0;
      i_meas <= 32'sd0;
    end else begin
      d_q20    = (!(^d === 1'bx)) ? ({52'd0, d} << 8) : 64'sd524288;
      om_d_q20 = ONE_Q20 - d_q20;

      temp = (om_d_q20 * V_BUS_Q20) >>> 20;
      temp = ((V_BAT_Q20 - temp) * TS_OVER_L) >>> 20;

      if (i_q20 + temp > I_LIMIT_Q20)       i_q20 <= I_LIMIT_Q20;
      else if (i_q20 + temp < -I_LIMIT_Q20) i_q20 <= -I_LIMIT_Q20;
      else                                  i_q20 <= i_q20 + temp;

      i_meas <= i_q20[31:0];
    end
  end

  //--------------------------------------------------------------------
  // Reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // Measurement
  //--------------------------------------------------------------------
  integer      k;
  integer      rail_count;
  integer      flip_count;
  real         err_sum;
  real         err_mean;
  real         rail_pct;
  real         flip_pct;
  reg  [11:0]  d_prev;
  integer      diff;

  integer      fail_count = 0;

  task run_point;
    input signed [31:0] lambda_in;
    input signed [31:0] alpha_in;
    input real          lambda_real;
    begin
      // Cold start for each point: the STC integrator holds the operating
      // point, so leaving it charged from the previous point would mix the
      // two tunings.
      stc_reset = 1'b1;
      lambda    = lambda_in;
      alpha     = alpha_in;
      i_ref     = 2 * $signed(ONE_Q20[31:0]);   // 2 A
      repeat (100) @(posedge clk);
      stc_reset = 1'b0;

      repeat (SETTLE_TICKS) @(posedge clk);

      rail_count = 0;
      flip_count = 0;
      err_sum    = 0.0;
      d_prev     = d;

      for (k = 0; k < MEASURE_TICKS; k = k + 1) begin
        @(posedge clk);
        err_sum = err_sum + (($itor(i_meas) - $itor(i_ref)) / 1048576.0 >= 0.0
                             ? ($itor(i_meas) - $itor(i_ref)) / 1048576.0
                             : ($itor(i_ref) - $itor(i_meas)) / 1048576.0);
        if (d == D_RAIL_HI || d == D_RAIL_LO) rail_count = rail_count + 1;
        diff = $signed({1'b0, d}) - $signed({1'b0, d_prev});
        if (diff < 0) diff = -diff;
        if (diff > 1800) flip_count = flip_count + 1;
        d_prev = d;
      end

      err_mean = err_sum / MEASURE_TICKS;
      rail_pct = (100.0 * rail_count) / MEASURE_TICKS;
      flip_pct = (100.0 * flip_count) / MEASURE_TICKS;

      $display("  lambda=%8.3f  alpha=%9.3f | mean error %7.4f A | at rail %6.2f %% | jumps %6.2f %%",
               lambda_real, $itor(alpha) / 4096.0, err_mean, rail_pct, flip_pct);

      // A point counts as control if the duty cycle spends most of the
      // some of the time off the rails AND the current also
      // resembles its reference. With only one of the two conditions, the
      // case of a gain so low it corrects nothing slips through: it never
      // hits a rail, and the current runs to the test limit.
      if (rail_pct < 50.0 && err_mean < ERR_LIMIT_A) begin
        $display("             ^ usable: follows the reference without sticking to the rails");
      end else begin
        fail_count = fail_count + 1;
        if (rail_pct >= 50.0)
          $display("             ^ rejected: the duty cycle lives at the rails");
        else
          $display("             ^ rejected: it stays off the rails but does not follow the reference");
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Secuencia
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Step 1: STC with the current surface");
    $display(" One converter, stiff bus, 2 A reference");
    $display("========================================");

    // The grid: four lambdas by three alphas. lambda sweeps the range the
    // arithmetic points at, since the proportional term is lambda*|s|^0.5 and
    // the output saturates at +/-1.0, so current errors around 0.5 A need a
    // lambda below unity; the 50 the design carried gives 35 and saturates
    // before it starts. alpha sweeps a factor of four, enough to show that it
    // moves the transient and not the steady-state error.
    //
    // Note this grid no longer contains the RTL power-up pair. Since the
    // 2026-09-15 sweep that pair is lambda = 0.01, alpha = 2, both below what
    // is swept here. That is not an omission to paper over by extending the
    // grid: this bench runs the battery branch at 24 V / 48 V with 200 uH and
    // a 2 A reference, while the new gains were measured on the
    // supercapacitor branch at 12.19 / 18.28 V with a 0.5 A reference.
    // Different operating points, and one sweep says nothing about the other.
    // What is needed is a second operating point in this bench. See
    // README.md.

    run_point(32'sh000000CD, 32'sh00032000,   0.050);
    run_point(32'sh000000CD, 32'sh00064000,   0.050);
    run_point(32'sh000000CD, 32'sh000C8000,   0.050);

    run_point(32'sh0000019A, 32'sh00032000,   0.100);
    run_point(32'sh0000019A, 32'sh00064000,   0.100);  // the power-up pair until 2026-09-15
    run_point(32'sh0000019A, 32'sh000C8000,   0.100);

    run_point(32'sh00000333, 32'sh00032000,   0.200);
    run_point(32'sh00000333, 32'sh00064000,   0.200);
    run_point(32'sh00000333, 32'sh000C8000,   0.200);

    run_point(32'sh00000800, 32'sh00032000,   0.500);
    run_point(32'sh00000800, 32'sh00064000,   0.500);
    run_point(32'sh00000800, 32'sh000C8000,   0.500);

    $display("========================================");
    $display(" %0d of 12 combinations control the current", 12 - fail_count);
    // The same verdict line as the rest of the suite, so a script can tell
    // whether the bench passed without understanding what it measures.
    if (fail_count == 0) $display(" ALL TESTS PASSED");
    else                 $display(" *** %0d FAILED ***", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
