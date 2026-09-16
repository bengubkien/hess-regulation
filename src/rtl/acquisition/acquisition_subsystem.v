// Wrapper around the Qsys modular ADC IP.
//
// Two pieces of logic:
//
//   1. A command sequencer that continuously requests conversions on channels
//      1 to 5.
//   2. A demultiplexer that takes the responses, which all arrive on one data
//      bus, and stores each channel's value in its own register.
//
// The rest of the design just reads the latest value of each channel.
//
// Note: the demux runs off a local counter rather than the channel field of
// the response, and that counter has no reset. See README.md.
//
//   clk               50 MHz.
//   reset_n           Active low.
//   adc_channel_1..5  Latest raw count for each channel.

module acquisition_subsystem (
    input         clk,
    input         reset_n,
    output        sampling_clk  /* synthesis noprune */,
    output [11:0] adc_channel_1,
    output [11:0] adc_channel_2,
    output [11:0] adc_channel_3,
    output [11:0] adc_channel_4,
    output [11:0] adc_channel_5
);

  // ADC IP interface
  // Commands to the ADC
  wire        w_adc_cmd_valid;
  wire [ 4:0] w_adc_cmd_channel;
  wire        w_adc_cmd_sop;  // Start of Packet
  wire        w_adc_cmd_eop;  // End of Packet
  wire        w_adc_cmd_ready;

  // Responses from the ADC
  wire        w_adc_rsp_valid;
  wire [ 4:0] w_adc_rsp_channel;
  wire [11:0] w_adc_rsp_data;
  wire        w_adc_rsp_sop;
  wire        w_adc_rsp_eop;

  // Controller state
  reg  [ 2:0] r_seq_channel = 3'b000;  // Current channel in the request sequence.

  // Output register per channel
  reg  [11:0] r_adc_ch1;
  reg  [11:0] r_adc_ch2;
  reg  [11:0] r_adc_ch3;
  reg  [11:0] r_adc_ch4;
  reg  [11:0] r_adc_ch5;

  //--------------------------------------------------------------------
  // ADC IP core
  //--------------------------------------------------------------------
  adc_qsys ADC_INST (
      .clk_clk(clk),
      .reset_reset_n(reset_n),
      .modular_adc_0_command_valid(w_adc_cmd_valid),
      .modular_adc_0_command_channel(w_adc_cmd_channel),
      .modular_adc_0_command_startofpacket(w_adc_cmd_sop),
      .modular_adc_0_command_endofpacket(w_adc_cmd_eop),
      .modular_adc_0_command_ready(w_adc_cmd_ready),
      .modular_adc_0_response_valid(w_adc_rsp_valid),
      .modular_adc_0_response_channel(w_adc_rsp_channel),
      .modular_adc_0_response_data(w_adc_rsp_data),
      .modular_adc_0_response_startofpacket(w_adc_rsp_sop),
      .modular_adc_0_response_endofpacket(w_adc_rsp_eop),
      .clock_bridge_sys_out_clk_clk(sampling_clk)
  );

  //--------------------------------------------------------------------
  // Command sequencer
  //--------------------------------------------------------------------
  // Continuously requests conversions on channels 1 to 5.
  assign w_adc_cmd_sop = 1'b1;
  assign w_adc_cmd_eop = 1'b1;
  assign w_adc_cmd_valid = 1'b1;  // Always ready to send a command
  assign w_adc_cmd_channel = r_seq_channel + 5'd1;  // The IP expects channels numbered from 1

  //--------------------------------------------------------------------
  // Response demultiplexer
  //--------------------------------------------------------------------
  // Capture the response data into the matching channel register.
  // Also advances the sequencer to the next channel.
  always @(posedge sampling_clk) begin
    if (w_adc_rsp_valid) begin
      case (r_seq_channel)
        3'b000: begin
          r_adc_ch5 <= w_adc_rsp_data;
          r_seq_channel <= 3'b001;
        end  // Canal 5
        3'b001: begin
          r_adc_ch1 <= w_adc_rsp_data;
          r_seq_channel <= 3'b010;
        end  // Canal 1
        3'b010: begin
          r_adc_ch2 <= w_adc_rsp_data;
          r_seq_channel <= 3'b011;
        end  // Canal 2
        3'b011: begin
          r_adc_ch3 <= w_adc_rsp_data;
          r_seq_channel <= 3'b100;
        end  // Canal 3
        default: begin
          r_adc_ch4 <= w_adc_rsp_data;
          r_seq_channel <= 3'b000;
        end  // Canal 4
      endcase
    end
  end

  //--------------------------------------------------------------------
  // Outputs
  //--------------------------------------------------------------------
  assign adc_channel_1 = r_adc_ch1;
  assign adc_channel_2 = r_adc_ch2;
  assign adc_channel_3 = r_adc_ch3;
  assign adc_channel_4 = r_adc_ch4;
  assign adc_channel_5 = r_adc_ch5;

endmodule
