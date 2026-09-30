// The whole communication chain: UART in and out, plus KLV framing.
//
//   1. uart_rx receives bytes on uart_rx_pin.
//   2. uart_rx_decoder checks the nine-byte command frames, applies the writes
//      to the control register bank and prepares the response.
//   3. telemetry_sequencer freezes the selected signals and hands out packets;
//      klv_packer chooses between those and the register response.
//   4. klv_tx serialises the packet and uart_tx sends it on uart_tx_pin.
//
// The two directions are not symmetric, and do not need to be:
//
//   PC -> board   Fixed nine-byte frame with a sync byte and CRC-16/MODBUS.
//                 These are commands: a corrupt one changes the state of a
//                 live converter, so it is checked before being applied.
//
//   board -> PC   KLV packets. Telemetry is thousands of samples a second and
//                 a corrupt one is a spike on a plot, which the host's range
//                 and continuity checks catch. The exception is key 4, the
//                 register response, which carries its own CRC because it is
//                 also control information.
//
//   clk             50 MHz, for the UART logic.
//   loop_clk        Control loop clock, for decoding and packing.
//   enable          Subsystem enable. Tied to 1 at the top level, since
//                   communication is the only way the control is configured.
//                   The port is kept so a testbench can reset the subsystem.
//   uart_rx_pin     Serial in, from ARDUINO_IO[0].
//   uart_tx_pin     Serial out, to ARDUINO_IO[1].
//
//   adc_channel_1..5  Raw ADC data to send.
//   s_1_live, s_2_live  Sliding surfaces, sfix32_En20.
//   d_1, d_2        Duty cycles, ufix12.
//   pwm_enable      PWM switches (SW[1:0]). Only published in status register
//                   0x70 so the host can see which stages are switching.
//
//   i_sc_ref..v_bus_ref  References decoded from UART.
//   lambda_sc..alpha_bat Super-twisting gains, registers 0x20-0x23, sfix32_En12.
//   control_config       Control configuration word decoded from UART.

`timescale 1ns / 1ps

module communication_subsystem (
    // Clocks and enable
    input clk,
    input loop_clk,
    input enable,

    // UART pins
    input  uart_rx_pin,
    output uart_tx_pin,

    // Data to transmit
    input [11:0] adc_channel_1,
    input [11:0] adc_channel_2,
    input [11:0] adc_channel_3,
    input [11:0] adc_channel_4,
    input [11:0] adc_channel_5,

    // Internal control variables, for selectable telemetry. They come from
    // the loop domain, where the sequencer runs, so nothing crosses.
    input signed [31:0] s_1_live,
    input signed [31:0] s_2_live,
    input        [11:0] d_1,
    input        [11:0] d_2,

    // Board status, for register 0x70
    input [ 1:0] pwm_enable,

    // Decoded references out
    output signed [31:0] i_sc_ref,
    output signed [31:0] i_bat_ref,
    output signed [31:0] v_sc_ref,
    output signed [31:0] v_bus_ref,

    // The gains the control actually has in use, registers 0x24-0x27. They
    // come from the loop and cross into clk_50 inside the decoder.
    input signed [31:0] lambda_sc_live,
    input signed [31:0] alpha_sc_live,
    input signed [31:0] lambda_bat_live,
    input signed [31:0] alpha_bat_live,

    // Super-twisting gains received over UART
    output signed [31:0] lambda_sc,
    output signed [31:0] alpha_sc,
    output signed [31:0] lambda_bat,
    output signed [31:0] alpha_bat,

    // Control configuration from UART
    output [15:0] control_config
);

  // Internal wires
  wire wr;
  wire [7:0] wr_data;
  wire [7:0] rd_data;
  wire rxDV;
  wire init_tx;
  wire bytes_sent;
  wire        telem_run;
  wire [12:0] telem_sel;
  wire [95:0] wr_stream_klv;

  // Sequencer to packer: one row chunk at a time.
  wire [95:0] chunk_packet;
  wire [ 7:0] chunk_len;
  wire        chunk_valid;
  wire        chunk_take;
  wire [15:0] telem_drops;
  wire [7:0] klv_len;
  wire uart_tx_active;
  wire uart_tx_done;

  // Register bank response: the decoder assembles it whole and the packer
  // copies it. Only the request and the acknowledgement cross domains, each
  // through two flip-flops on the receiving side.
  wire [95:0] resp_packet;
  wire resp_req;
  wire resp_ack;

  //--------------------------------------------------------------------
  // Submodules
  //--------------------------------------------------------------------

  // UART receiver
  uart_rx #(
      .CLKS_PER_BIT(54)
  ) UART_RX_INST (
      .clk(clk),
      .serial_data(uart_rx_pin),
      .data_valid(rxDV),
      .received_byte(rd_data)
  );

  // Command decoder and register bank
  uart_rx_decoder RX_DECODER_INST (
      .clk(loop_clk),
      .clk_50(clk),
      .reset_n(enable),
      .data_valid(rxDV),
      .received_byte(rd_data),
      .resp_ack(resp_ack),
      .pwm_enable(pwm_enable),
      .telem_drops(telem_drops),
      .telem_run(telem_run),
      .telem_sel(telem_sel),
      .resp_packet(resp_packet),
      .resp_req(resp_req),
      .control_config(control_config),
      .i_sc_ref(i_sc_ref),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref(v_sc_ref),
      .v_bus_ref(v_bus_ref),
      .lambda_sc(lambda_sc),
      .alpha_sc(alpha_sc),
      .lambda_bat(lambda_bat),
      .alpha_bat(alpha_bat),
      .lambda_sc_live(lambda_sc_live),
      .alpha_sc_live(alpha_sc_live),
      .lambda_bat_live(lambda_bat_live),
      .alpha_bat_live(alpha_bat_live)
  );

  // Telemetry sequencer: freezes the selected signals at one
  // loop instant and hands them out a packet at a time.
  //
  // acquisition_subsystem fixes the ADC channel order: 1=i_sc, 2=v_bus,
  // 3=i_bat, 4=v_sc, 5=v_bat, the same as in processing_subsystem.
  //
  // The ADC channels are 12 bits and the sequencer ports are 16, so the zero
  // extension is written out. Without it the top four bits of each sample are
  // unconnected: z in simulation, tied low by the synthesiser. Same for the
  // duty cycles.
  telemetry_sequencer TELEMETRY_SEQ_INST (
      .clk(loop_clk),
      .reset_n(enable),
      .enable(telem_run),
      .sel(telem_sel),
      .take(chunk_take),

      .s_1({s_1_live}),
      .s_2({s_2_live}),
      .i_sc({4'b0, adc_channel_1}),
      .alpha_1(alpha_bat_live),
      .lambda_1(lambda_bat_live),
      .i_bat({4'b0, adc_channel_3}),
      .alpha_2(alpha_sc_live),
      .lambda_2(lambda_sc_live),
      .v_bus({4'b0, adc_channel_2}),
      .v_sc({4'b0, adc_channel_4}),
      .v_bat({4'b0, adc_channel_5}),
      .d_1({4'b0, d_1}),
      .d_2({4'b0, d_2}),

      .chunk_packet(chunk_packet),
      .chunk_len(chunk_len),
      .chunk_valid(chunk_valid),
      .div(),
      .drops(telem_drops)
  );

  // KLV packer
  klv_packer KLV_PACKER_INST (
      .clk(loop_clk),
      .reset_n(enable),
      .telem_run(telem_run),
      .pack_trigger(bytes_sent),
      .resp_req(resp_req),
      .resp_packet(resp_packet),
      .resp_ack(resp_ack),
      .chunk_packet(chunk_packet),
      .chunk_len(chunk_len),
      .chunk_valid(chunk_valid),
      .chunk_take(chunk_take),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .send_trigger(init_tx)
  );

  // The packer publishes data and start together on loop_clk. Wait for the
  // start to cross two clk-domain FFs before klv_tx captures the packet.
  // Data remains held until bytes_sent returns low (<4 us, before the next
  // packer edge), and throughout transmission. SDC bounds this bundled data
  // path to 20 ns; earliest capture is two 50 MHz periods after publication.
  (* async_reg = "true" *) reg tx_start_meta = 0, tx_start_sync = 0;
  always @(posedge clk) begin
    if (!enable) begin
      tx_start_meta <= 0;
      tx_start_sync <= 0;
    end else begin
      tx_start_meta <= init_tx;
      tx_start_sync <= tx_start_meta;
    end
  end

  // KLV packet transmitter
  klv_tx KLV_TX_INST (
      .clk(clk),
      .reset_n(enable),
      .start_packet_tx(tx_start_sync),
      .uart_tx_active(uart_tx_active),
      .uart_tx_done(uart_tx_done),
      .klv_packet(wr_stream_klv),
      .klv_packet_len(klv_len),
      .data_valid(wr),
      .packet_tx_done(bytes_sent),
      .klv_tx_byte(wr_data)
  );

  // Transmisor UART
  uart_tx #(
      .CLKS_PER_BIT(54)
  ) UART_TX_INST (
      .clk(clk),
      .data_valid(wr),
      .byte_to_send(wr_data),
      .tx_active(uart_tx_active),
      .serial_data(uart_tx_pin),
      .tx_done(uart_tx_done)
  );

endmodule
