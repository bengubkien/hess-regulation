/**
 * @file pwm_subsystem.v
 * @brief Dual-converter complementary PWM subsystem with bundled CDC transfer.
 * @ingroup peripherals
 *
 * Transfers `duty_cycle_1` and `duty_cycle_2` coherently from `duty_clk`
 * (`250 kHz`) into `pwm_clk` (`81.94 MHz`) via a toggle handshake, synchronises
 * `reset_n` locally, and drives two `pwm_generator` instances.
 *
 * @param duty_clk          Control clock the duty words arrive on (250 kHz).
 * @param reset_n           Active-low system reset (synchronised locally).
 * @param pwm_clk           PWM counter clock (81.94 MHz).
 * @param duty_cycle_1, _2  12-bit duty commands (1 = battery, 2 = SC).
 * @param pwm_1_enable, _2  Hardware switch enables (`SW[0]`, `SW[1]`).
 * @param pwm_*_active_led  Active-stage LED outputs (`LEDR[6]`, `LEDR[7]`).
 * @param pwm_*_low, _high  Complementary low/high-side gate outputs.
 */

`timescale 1ns / 1ps

module pwm_subsystem (
    // Inputs
    input        duty_clk,
    input        reset_n,
    input        pwm_clk,
    input [11:0] duty_cycle_1,
    input [11:0] duty_cycle_2,
    input        pwm_1_enable,
    input        pwm_2_enable,

    // Outputs
    output pwm_1_active_led,
    output pwm_2_active_led,
    output pwm_1_low,
    output pwm_1_high,
    output pwm_2_low,
    output pwm_2_high
);

  //----------- Internal PWM wires -----------
  wire pwm1A, pwm1B;  // PWM generator 1 outputs
  wire pwm2A, pwm2B;  // PWM generator 2 outputs

  // reset_n is generated at 50 MHz. Only these two reset synchronizer FFs
  // may see its asynchronous release; all PWM state receives local release.
  (* async_reg = "true" *) reg reset_meta = 0, reset_sync = 0;
  always @(posedge pwm_clk or negedge reset_n) begin
    if (!reset_n) begin
      reset_meta <= 0;
      reset_sync <= 0;
    end else begin
      reset_meta <= 1;
      reset_sync <= reset_meta;
    end
  end

  // Bundled transfer from loop_clk to pwm_clk. The inputs are the registered
  // control_subsystem outputs: they change on duty_clk and hold for 4 us.
  // A toggle from that same edge crosses two FFs before the pair is captured.
  // Capture takes at most three 81.94 MHz clocks (<37 ns), well inside the
  // 4 us hold interval. Do not use this interface with a slower destination
  // clock or combinational duty inputs. SDC bounds the data path to 12 ns.
  // Both clocks run even while PWM is disabled. No per-bit bus synchronizers.
  reg duty_request = 0;
  reg req_seen = 0;
  (* async_reg = "true" *) reg req_meta = 0, req_sync = 0;
  reg [23:0] duty_received = 0;
  always @(posedge duty_clk) begin
    if (!reset_n) begin
      duty_request <= 0;
    end else begin
      duty_request <= ~duty_request;
    end
  end
  always @(posedge pwm_clk or negedge reset_sync) begin
    if (!reset_sync) begin
      req_meta <= 0;
      req_sync <= 0;
      duty_received <= 0;
      req_seen <= 0;
    end else begin
      req_meta <= duty_request;
      req_sync <= req_meta;
      if (req_sync != req_seen) begin
        duty_received <= {duty_cycle_2, duty_cycle_1};
        req_seen <= req_sync;
      end
    end
  end

  //--------------------------------------------------------------------
  // PWM generators
  //--------------------------------------------------------------------

  pwm_generator PWM_1_INST (
      .pwm_clk(pwm_clk),
      .pwm_en(pwm_1_enable & reset_sync),
      .duty_cycle(duty_received[11:0]),
      .pwm_active(pwm_1_active_led),
      .pwm_low(pwm1A),
      .pwm_high(pwm1B)
  );

  pwm_generator PWM_2_INST (
      .pwm_clk(pwm_clk),
      .pwm_en(pwm_2_enable & reset_sync),
      .duty_cycle(duty_received[23:12]),
      .pwm_active(pwm_2_active_led),
      .pwm_low(pwm2A),
      .pwm_high(pwm2B)
  );

  //--------------------------------------------------------------------
  // Route the PWM signals to the output pins.
  //--------------------------------------------------------------------
  // A disabled converter is forced low.

  // Convertidor 1
  assign pwm_1_high = (pwm_1_enable) ? pwm1B : 1'b0;  // High-side (1-D1)
  assign pwm_1_low  = (pwm_1_enable) ? pwm1A : 1'b0;  // Low-side (D1)

  // Convertidor 2
  assign pwm_2_high = (pwm_2_enable) ? pwm2B : 1'b0;  // High-side (1-D2)
  assign pwm_2_low  = (pwm_2_enable) ? pwm2A : 1'b0;  // Low-side (D2)

endmodule
