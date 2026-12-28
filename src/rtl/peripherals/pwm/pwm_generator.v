/**
 * @file pwm_generator.v
 * @brief Single-channel 12-bit complementary PWM with 1-tick dead time.
 * @ingroup peripherals
 *
 * Runs a 4096-tick period (~20 kHz at 81.94 MHz) and latches `duty_cycle` once
 * per period at `phase == 0`. Gate outputs are registered to prevent glitches,
 * disabling asynchronously on `pwm_en = 0` and re-enabling after 2 sync ticks.
 *
 * @param pwm_clk     PWM counter clock (81.94 MHz).
 * @param pwm_en      Output enable (async off, 2-FF sync on).
 * @param duty_cycle  Coherent 12-bit duty command in `pwm_clk` domain.
 * @param pwm_active  Pass-through enable indicator.
 * @param pwm_low     Low-side gate drive (registered).
 * @param pwm_high    High-side complementary gate drive (registered).
 */
`timescale 1ns/1ps
module pwm_generator (
    input pwm_clk,
    input pwm_en,
    input [11:0] duty_cycle,
    output pwm_active,
    output pwm_low,
    output pwm_high
);
  // Disable asynchronously, enable only after two PWM clock edges.
  reg en_meta = 0, en_sync = 0;
  always @(posedge pwm_clk or negedge pwm_en) begin
    if (!pwm_en) begin
      en_meta <= 0;
      en_sync <= 0;
    end else begin
      en_meta <= 1;
      en_sync <= en_meta;
    end
  end

  reg [11:0] phase = 0;
  reg [11:0] period_duty = 0;
  reg low_q = 0, high_q = 0;
  always @(posedge pwm_clk or negedge pwm_en) begin
    if (!pwm_en) begin
      phase <= 0;
      period_duty <= 0;
      low_q <= 0;
      high_q <= 0;
    end else if (!en_sync) begin
      phase <= 0;
      period_duty <= 0;
      low_q <= 0;
      high_q <= 0;
    end else begin
      phase <= phase + 12'd1;
      if (phase == 0) begin
        period_duty <= duty_cycle;
        low_q <= 0;
        high_q <= 0;
      end else begin
        low_q <= (phase <= period_duty);
        // A 13-bit threshold avoids wrapping D+1 at full scale.
        high_q <= ({1'b0, phase} > ({1'b0, period_duty} + 13'd1));
      end
    end
  end
  assign pwm_low = low_q;
  assign pwm_high = high_q;
  assign pwm_active = pwm_en;
endmodule
