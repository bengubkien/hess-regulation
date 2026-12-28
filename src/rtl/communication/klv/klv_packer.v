/**
 * @file klv_packer.v
 * @brief Arbitrates outbound KLV packets between register responses and telemetry.
 * @ingroup communication
 *
 * Packet layout: `0xFF | {key[3:0], len[3:0]} | value[0..len-1]` (max 12 bytes).
 * Keys `0..3` carry telemetry row chunks; key `4` carries CRC-protected
 * register responses. When `pack_trigger` indicates `klv_tx` is free, pending
 * `resp_req` (4-phase handshake via `resp_ack`) takes priority over
 * `chunk_valid` without ever splitting an in-flight telemetry packet.
 *
 * @param clk             Control loop clock (250 kHz).
 * @param reset_n         Synchronous, active low.
 * @param telem_run       Telemetry enabled (register `0x01`).
 * @param pack_trigger    High when `klv_tx` is idle and ready for a packet.
 * @param resp_req        Response pending (`clk_50` domain, synchronised here).
 * @param resp_packet     Pre-built 12-byte response packet (with CRC).
 * @param resp_ack        4-phase handshake acknowledgement (`clk` domain).
 * @param chunk_packet    Next telemetry chunk from `telemetry_sequencer`.
 * @param chunk_len       Total telemetry chunk length in bytes.
 * @param chunk_valid     High when a telemetry chunk is ready.
 * @param chunk_take      1-cycle pulse consuming the offered chunk.
 * @param klv_packet      Published packet payload for `klv_tx`.
 * @param klv_packet_len  Published packet length in bytes.
 * @param send_trigger    Start pulse to `klv_tx` (synchronised in wrapper).
 */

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
