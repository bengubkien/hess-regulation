// Decides which KLV packet goes out over the UART: the register bank's
// response, or the next chunk of a telemetry row.
//
// Triggered by pack_trigger, which is klv_tx's "transmitter free" signal. As
// long as there is something to send the loop feeds itself and telemetry flows
// without anyone asking for it byte by byte.
//
// Packet layout:
//   byte 0     fixed header, 0xFF
//   byte 1     [7:4] key, [3:0] length of the value field in bytes
//   byte 2..N  value
//
// The length field is 4 bits and the internal path is 96 bits, so a packet
// cannot exceed twelve bytes: two of header and ten of data.
//
// Keys
// ----
//   0-3   the chunks of a telemetry row, in order: packet k carries key k.
//         The key *is* the chunk number, so the first packet of each row
//         carries key 0 and the host resynchronises on it. The host knows
//         which signals and widths are inside from the mask it sent, which is
//         why the value carries no identifiers, sample number, timestamp or
//         CRC: raw data and nothing else.
//
//         Four is enough. With telemetry_planner's canonical order, none of
//         the 8191 possible selections needs a fifth packet.
//
//   4     the register bank response. Carries its own CRC because it is also
//         control information.
//
//   5-15  free.
//
// There are two packet sources and the response has priority:
//
//   1. resp_req: the decoder finished a command frame and left a response in
//      resp_packet with its CRC already computed. This module does not
//      interpret it, it copies it and acknowledges with resp_ack. A four-phase
//      handshake, so a response is sent exactly once even if the trigger
//      repeats.
//
//   2. chunk_valid: the sequencer has a row chunk waiting. It is taken with
//      chunk_take, a one-cycle pulse telling it to move to the next.
//
// That priority is the right way round: telemetry repeats thousands of times a
// second and losing a packet costs nothing, while a response happens once and
// the host is waiting on a deadline.
//
// Priority does not mean it goes first. command_case is read one cycle later
// than it is written, so one or two telemetry packets can fit between the
// request crossing domains and the response going out.
//
// What is guaranteed is that a response never splits a telemetry packet: this
// module only chooses what to build, and only once the transmitter is free.
// klv_tx also copies the packet and its length into its own registers when it
// starts, so even a mid-flight change of chunk_packet cannot corrupt what is
// already going out.
//
//   clk             Control loop clock.
//   reset_n         Synchronous, active low.
//   telem_run       Telemetry enabled, register 0x01.
//   pack_trigger    Transmitter free: a packet may be built.
//   resp_req        A response is ready (clk_50 domain).
//   resp_packet     The whole response, CRC included.
//   resp_ack        The response was taken (clk domain).
//   chunk_packet    The row chunk offered by the sequencer.
//   chunk_len       Its total length in bytes.
//   chunk_valid     A chunk is waiting.
//   chunk_take      One-cycle pulse: the chunk was taken.
//   klv_packet      The assembled packet.
//   klv_packet_len  Its total length in bytes.
//   send_trigger    Pulse to start the transmission in klv_tx.

`timescale 1ns / 1ps

module klv_packer (
    input                 clk           ,
    input                 reset_n       ,
    input                 telem_run     ,
    input                 pack_trigger  ,
    input                 resp_req      ,
    input      [12*8-1:0] resp_packet   ,
    output reg            resp_ack      ,
    input      [12*8-1:0] chunk_packet  ,
    input      [7     :0] chunk_len     ,
    input                 chunk_valid   ,
    output reg            chunk_take    ,

    output     [12*8-1:0] klv_packet    ,
    output     [7     :0] klv_packet_len,
    output reg            send_trigger
);
  //------------------------------------------------------------------
  // Internal selector
  //------------------------------------------------------------------
  // Not KLV keys or register values: these just name what is being built.
  localparam [1:0] SRC_IDLE      = 2'd0;
  localparam [1:0] SRC_TELEMETRY = 2'd1;
  localparam [1:0] SRC_RESPONSE  = 2'd2;

  //------------------------------------------------------------------
  // Internal registers
  //------------------------------------------------------------------
  reg  [ 1:0] command_case = SRC_IDLE;  // which source was chosen
  reg  [ 7:0] klv_packet_len_r       ;  // internal length
  reg  [95:0] klv_packet_r           ;  // internal packet

  //------------------------------------------------------------------
  // Response request, crossed from the clk_50 domain
  //------------------------------------------------------------------
  // Only the request bit crosses, through two flip-flops. resp_packet needs no
  // synchronising because the decoder holds it still while resp_req is high
  // and does not touch it until it sees the acknowledgement fall.
  reg  req_meta = 1'b0;
  reg  req_sync = 1'b0;
  wire resp_pending   ;

  always @(posedge clk) begin
    req_meta <= resp_req;
    req_sync <= req_meta;
  end

  // Once acknowledged the response stops being pending even if the request is
  // still high. That is what stops it being sent twice while the decoder
  // notices the acknowledgement.
  assign resp_pending = req_sync & ~resp_ack;

  //------------------------------------------------------------------
  // Outputs
  //------------------------------------------------------------------

  assign klv_packet_len = klv_packet_len_r;
  assign klv_packet     = klv_packet_r    ;

  //------------------------------------------------------------------
  // Packing
  //------------------------------------------------------------------
  always @(posedge clk) begin
    if (!reset_n) begin
      command_case <= SRC_IDLE;
      send_trigger <= 1'b0    ;
      resp_ack     <= 1'b0    ;
      chunk_take   <= 1'b0    ;
    end else begin
      send_trigger <= 1'b0;
      chunk_take   <= 1'b0;

      // Close the handshake: the acknowledgement drops once the decoder has
      // withdrawn its request.
      if (!req_sync) resp_ack <= 1'b0;

      if (pack_trigger == 1) begin
        if (resp_pending)   command_case <= SRC_RESPONSE ;
        else if (telem_run) command_case <= SRC_TELEMETRY;
        else                command_case <= SRC_IDLE     ;

        case (command_case)
          SRC_IDLE: begin
            klv_packet_len_r <= 8'b0;
            send_trigger     <= 1'b0;
          end

          // The sequencer may have nothing ready: tens of loop cycles pass
          // between one row and the next. Then nothing is built and it is
          // checked again next cycle, which is free because pack_trigger
          // stays high while the transmitter is idle.
          SRC_TELEMETRY: begin
            if (chunk_valid) begin
              klv_packet_len_r <= chunk_len   ;
              klv_packet_r     <= chunk_packet;
              send_trigger     <= 1'b1        ;
              chunk_take       <= 1'b1        ;
            end
          end

          // The register bank response arrives fully assembled, header and
          // CRC included. Here it is only copied and acknowledged.
          //
          // The last two lines are what stops it being sent twice, and both
          // are needed. command_case is read one cycle later than it is
          // written, so this branch is evaluated again after the selection has
          // already gone back to telemetry:
          //
          //   - resp_ack as a guard covers the immediate return, next cycle.
          //   - Putting command_case back to telemetry covers the distant
          //     return, which is the one that matters: pack_trigger stays low
          //     while the packet goes out, so command_case is not updated for
          //     all that time. The acknowledgement, on the other hand, drops
          //     in about 12 us when the decoder sees the handshake close. Once
          //     the transmitter frees up the guard is gone and this branch
          //     would fire again with the stale response.
          SRC_RESPONSE: begin
            if (!resp_ack) begin
              klv_packet_len_r <= 8'd12      ;
              klv_packet_r     <= resp_packet;
              send_trigger     <= 1'b1       ;
              resp_ack         <= 1'b1       ;
            end
            command_case <= telem_run ? SRC_TELEMETRY : SRC_IDLE;
          end

          default: command_case <= SRC_IDLE;
        endcase
      end
    end
  end
endmodule
