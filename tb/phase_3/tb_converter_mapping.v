`timescale 1ns/1ps
// Hardware-tag regression: exercise the real top-level wiring and controllers.
// Only the vendor clock/ADC IP is replaced; analog channel IDs stay distinct.
module tb_converter_mapping;
  reg clk = 0;
  always #10 clk = ~clk;
  reg [9:0] sw = 0;
  reg [15:0] config_word = 0;
  wire [9:0] leds;
  wire [15:0] io;
  assign io[0] = 1'b1; // UART idle
  boost dut(.MAX10_CLK1_50(clk), .KEY(2'b11), .SW(sw), .LEDR(leds),
            .ARDUINO_IO(io), .HEX0(), .HEX1(), .HEX2(), .HEX3(), .HEX4(), .HEX5());

  task settle;
    begin
      repeat (8) @(posedge dut.loop_clk);
      #100;
    end
  endtask

  task check_enables;
    input bat, sc;
    begin
      if (dut.CONTROL_SUBSYSTEM_INST.PI_I_BAT_INST.reset_n !== bat ||
          dut.CONTROL_SUBSYSTEM_INST.PI_I_SC_INST.reset_n !== sc)
        $fatal(1, "PI controllers released by the wrong switch");
      if (dut.CONTROL_SUBSYSTEM_INST.PI_V_SC_INST.reset_n !== bat ||
          dut.CONTROL_SUBSYSTEM_INST.PI_V_BUS_INST.reset_n !== sc)
        $fatal(1, "outer PI controllers released by the wrong switch");
    end
  endtask

  integer k, battery_pulses, sc_pulses;
  initial begin
    force dut.reset_n = 0;
    force dut.control_config = config_word;
    force dut.i_bat = 32'sd0;
    force dut.i_sc = 32'sd0;
    force dut.i_bat_ref = 32'sd1048576;  // distinct current errors: -1, -4
    force dut.i_sc_ref = 32'sd4194304;
    force dut.v_sc = 32'sd12582912;     // 12 V
    force dut.v_bat = 32'sd25165824;    // 24 V
    force dut.v_bus = 32'sd50331648;    // 48 V
    force dut.v_sc_ref = 32'sd12582912;
    force dut.v_bus_ref = 32'sd50331648;
    force dut.lambda_bat = 32'sd409;    // 0.1
    force dut.lambda_sc = 32'sd819;     // 0.2
    force dut.alpha_bat = 32'sd8192;
    force dut.alpha_sc = 32'sd4096;
    settle;
    force dut.reset_n = 1;
    settle;

    // Pin names and ADC identities are independent numbering namespaces.
    if (dut.PROCESSING_SUBSYSTEM_INST.adc_ch_1_raw !== 12'h111 ||
        dut.PROCESSING_SUBSYSTEM_INST.adc_ch_2_raw !== 12'h222 ||
        dut.PROCESSING_SUBSYSTEM_INST.adc_ch_3_raw !== 12'h333 ||
        dut.PROCESSING_SUBSYSTEM_INST.adc_ch_4_raw !== 12'h444 ||
        dut.PROCESSING_SUBSYSTEM_INST.adc_ch_5_raw !== 12'h555)
      $fatal(1, "ADC channel wiring changed");

    config_word = 16'h0006; // both PI cascades, with distinct stage enables
    sw[1:0] = 2'b01;
    settle;
    check_enables(1, 0);
    if (leds[7:6] !== 2'b01 || io[13:12] !== 2'b00)
      $fatal(1, "SW[0] must enable only battery IO10/11 and LED6");
    sw[1:0] = 2'b10;
    settle;
    check_enables(0, 1);
    if (leds[7:6] !== 2'b10 || io[11:10] !== 2'b00)
      $fatal(1, "SW[1] must enable only SC IO12/13 and LED7");

    // With PI held reset, feedforward gives 1-24/48 and 1-12/48.
    sw[1:0] = 0;
    config_word = 16'h0008;
    force dut.i_bat_ref = 32'sd0;
    force dut.i_sc_ref = 32'sd0;
    settle;
    if (dut.d_1 !== 12'd2047 || dut.d_2 !== 12'd3071)
      $fatal(1, "battery/SC feedforward duty identities crossed: %d %d", dut.d_1, dut.d_2);

    // STC surfaces, fixed gains, controller resets and adaptive-law resets.
    force dut.i_bat_ref = 32'sd1048576;
    force dut.i_sc_ref = 32'sd4194304;
    config_word = 16'h0031;
    sw[1:0] = 2'b01;
    settle;
    if (dut.s_1_live !== -32'sd1048576 || dut.s_2_live !== -32'sd4194304)
      $fatal(1, "numbered surfaces must be battery 1 / SC 2");
    if (dut.CONTROL_SUBSYSTEM_INST.STC_BAT_INST.reset !== 0 ||
        dut.CONTROL_SUBSYSTEM_INST.STC_SC_INST.reset !== 1 ||
        dut.CONTROL_SUBSYSTEM_INST.ADAPTIVE_BAT_INST.reset !== 0 ||
        dut.CONTROL_SUBSYSTEM_INST.ADAPTIVE_SC_INST.reset !== 1)
      $fatal(1, "battery STC/adaptation gating crossed");
    sw[1:0] = 2'b10;
    settle;
    if (dut.CONTROL_SUBSYSTEM_INST.STC_BAT_INST.reset !== 1 ||
        dut.CONTROL_SUBSYSTEM_INST.STC_SC_INST.reset !== 0 ||
        dut.CONTROL_SUBSYSTEM_INST.ADAPTIVE_BAT_INST.reset !== 1 ||
        dut.CONTROL_SUBSYSTEM_INST.ADAPTIVE_SC_INST.reset !== 0)
      $fatal(1, "SC STC/adaptation gating crossed");

    config_word = 16'h0001; // fixed, distinct gains
    sw[1:0] = 2'b11;
    settle;
    if (dut.d_1 >= dut.d_2)
      $fatal(1, "distinct STC gains/errors reached the wrong duties");
    if (dut.CONTROL_SUBSYSTEM_INST.DECOUPLING_INST.w_1 !== dut.CONTROL_SUBSYSTEM_INST.STC_BAT_INST.u ||
        dut.CONTROL_SUBSYSTEM_INST.DECOUPLING_INST.w_2 !== dut.CONTROL_SUBSYSTEM_INST.STC_SC_INST.u)
      $fatal(1, "mathematical decoupling channels changed physical identity");
    if (dut.COMMUNICATION_SUBSYSTEM_INST.TELEMETRY_SEQ_INST.lambda_1 !== 32'sd409 ||
        dut.COMMUNICATION_SUBSYSTEM_INST.TELEMETRY_SEQ_INST.lambda_2 !== 32'sd819 ||
        dut.COMMUNICATION_SUBSYSTEM_INST.TELEMETRY_SEQ_INST.alpha_1 !== 32'sd8192 ||
        dut.COMMUNICATION_SUBSYSTEM_INST.TELEMETRY_SEQ_INST.alpha_2 !== 32'sd4096)
      $fatal(1, "numbered telemetry gains crossed");
    battery_pulses = 0;
    sc_pulses = 0;
    repeat (9000) begin
      @(posedge dut.pwm_clk); #1;
      if (io[10]) battery_pulses = battery_pulses + 1;
      if (io[12]) sc_pulses = sc_pulses + 1;
      if (io[11:10] !== {dut.PWM_SUBSYSTEM_INST.pwm_1_high, dut.PWM_SUBSYSTEM_INST.pwm_1_low} ||
          io[13:12] !== {dut.PWM_SUBSYSTEM_INST.pwm_2_high, dut.PWM_SUBSYSTEM_INST.pwm_2_low})
        $fatal(1, "PWM outputs left their physical pin pairs");
    end
    if (battery_pulses == 0 || sc_pulses <= battery_pulses)
      $fatal(1, "physical PWM pulse counts disagree with battery/SC duties");

    // All eight display selections retain their physical variable associations.
    force dut.i_bat = 32'sd3145728;
    force dut.i_sc = 32'sd7340032;
    for (k = 0; k < 8; k = k + 1) begin
      sw[9:7] = k;
      settle;
      case (k)
        0: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.i_bat) $fatal(1, "display battery current");
        1: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.ibat_ref_display) $fatal(1, "display battery reference");
        2: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.v_sc) $fatal(1, "display battery outer voltage");
        3: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.v_sc_ref) $fatal(1, "display battery outer reference");
        4: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.i_sc) $fatal(1, "display SC current");
        5: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.isc_ref_display) $fatal(1, "display SC reference");
        6: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.v_bus) $fatal(1, "display SC outer voltage");
        7: if (dut.DISPLAY_SUBSYSTEM_INST.selected_data !== dut.v_bus_ref) $fatal(1, "display SC outer reference");
      endcase
    end
    sw[1:0] = 0;
    #1;
    if (io[13:10] !== 4'b0) $fatal(1, "switch-off must immediately suppress both pin pairs");
    $display("PASS: hardware converter mapping, preserved ADC/pins, PI/STC/adaptation, telemetry and display");
    $finish;
  end
  initial begin
    #10000000;
    $fatal(1, "converter mapping test timed out");
  end
endmodule

module clk_generator(input clk, input reset, output reg pwm_clk = 0, output reg loop_clk = 0);
  always #6.101695 pwm_clk = ~pwm_clk;
  always #2000 loop_clk = ~loop_clk;
endmodule

module acquisition_subsystem(input clk, input reset_n, output sampling_clk,
    output [11:0] adc_channel_1, adc_channel_2, adc_channel_3, adc_channel_4, adc_channel_5);
  assign sampling_clk = clk;
  assign adc_channel_1 = 12'h111;
  assign adc_channel_2 = 12'h222;
  assign adc_channel_3 = 12'h333;
  assign adc_channel_4 = 12'h444;
  assign adc_channel_5 = 12'h555;
endmodule
