// Decodes the command frames arriving over UART, holds the control register
// bank, and assembles the response packet.
//
// Runs in two clock domains, clk (the control loop) and clk_50.
//
// Command frame
// -------------
// Everything the host sends arrives in the same fixed nine-byte shape:
//
//     AA | OP | ADDR | V3 | V2 | V1 | V0 | CRC_LO | CRC_HI
//
//   AA     Sync byte. 0xAA (10101010) because a stuck line cannot produce it,
//          and because it differs from telemetry's 0xFF, so a capture of the
//          wire shows which direction each byte came from.
//   OP     1 to write, 2 to read.
//   ADDR   Which register. Map below.
//   VALUE  Four bytes, big endian. Ignored on a read but sent anyway: the
//          frame is fixed length so the FSM counts to nine and never has to
//          interpret a length field.
//   CRC16  CRC-16/MODBUS over the seven preceding bytes, sync included, least
//          significant byte first. A mismatch discards the whole frame.
//
// Test vector, to check against the host implementation:
//
//     AA 01 00 00 00 00 04  ->  CRC = 0x1811  ->  on the wire: 11 18
//
// Response
// --------
// Every valid frame produces a response, which this module assembles whole,
// its own CRC included, and hands to klv_packer on resp_packet. It is a KLV
// packet with key 4, just above the telemetry keys:
//
//     FF | 4A | OP | STATUS | ADDR_H | ADDR_L | V3 V2 V1 V0 | CRC_LO CRC_HI
//
// STATUS says what happened, and the value is the one that ended up in the
// register, not the one asked for. Writing one value and being told another is
// information: it means the write was masked or rejected.
//
// A frame with a bad CRC produces no response, because its address is not
// trustworthy either: you cannot say "the write to register X failed" without
// knowing whether X is what was actually asked for. The host sees silence.
// There is no sliding resynchronisation either; after a failed CRC the FSM
// returns to IDLE and waits for the next sync byte.
//
// Register map
// ------------
//   0x00       control configuration word
//   0x01       transmission mode (0 stopped, 1-7 the KLV modes)
//   0x02       telemetry signal mask
//   0x03       sample divider (read only)
//   0x04       dropped rows (read only)
//   0x10-0x13  i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref
//   0x20-0x23  lambda and alpha, converter 1 then converter 2
//   0x24-0x27  the same four gains actually in use (read only)
//   0x28-0x2F  reserved: the rest of the super-twisting gains
//   0x30-0x3F  reserved: PI gains
//   0x70       board status (read only)
//
// 0x00 is bit-aligned one to one with control_subsystem's control_config bus,
// so nothing has to reorder it. See README.md for the bit map. The register
// holds sixteen bits rather than eight: the frame value field was always 32,
// so widening it costs nothing on the wire and avoids having to do it later
// with eight-bit bitstreams already in the field.
//
// 0x20-0x23 are the super-twisting gains in sfix32_En12, the format stc.v
// wants. A negative gain is rejected with ST_RANGE: both are positive by
// construction, and a flipped sign does not give worse control but control
// that pushes the wrong way off the sliding surface. There is no upper limit;
// a huge gain saturates the duty cycle, which shows immediately and breaks
// nothing, and any bound chosen here would be invented.
//
// 0x24-0x27 are what the control actually has in use, in the same format and
// order. Two different things, hence two address blocks: 0x20 is what was
// asked for, 0x24 is what is happening. They agree with the adaptive law off.
// With it on, the law drives lambda and alpha and 0x20 is stored without
// effect, so the host needs 0x24 to plot how the gain evolves, which is the
// only part of the law observable from outside.
//
// Those four cross from the loop domain to clk_50 the same way the references
// cross the other direction: the loop copies them into shadow registers every
// 256 cycles, about a millisecond, and toggles a bit; that bit passes through
// two flip-flops and its edge triggers the copy on the other side.
// Synchronising 128 bits by hand would let a word be read split between two
// values.
//
// 0x70 is the board status, read only, and reflects things the host cannot
// know otherwise because it does not decide them:
//   bit 0      converter 1 PWM switch (SW[0])
//   bit 1      converter 2 PWM switch (SW[1])
//   bits 2-31  unused
//
// It exists for the host's interlock. Changing sliding surface, or entering
// and leaving the decoupling, with the converters switching makes the control
// action jump, so the host blocks those changes while a stage is enabled. To
// block them it has to see the switches, which are physical.
//
// The interlock is the host's, not the board's: no write to 0x00 is rejected
// here because of the switch state. That is deliberate. The board has to stay
// operable from any terminal, and a firmware lockout would be one more way to
// leave it stuck with no way out.
//
// The switches are asynchronous inputs, so they go through two flip-flops
// before being read. Bounce is not filtered: the answer is what the switch
// says at the instant of the read, and a bounce is far shorter than the time
// between two host reads.
//
// 0x70 is also how the host says hello. There is no identification register:
// what the host needs on connecting is not which version is on the other side
// but whether anything there understands these frames, and a read answering at
// all covers that. It means the board recognised the sync byte, checked the
// CRC and replied to the requested address, which no old bitstream does by
// accident.
//
//   clk              Control loop clock.
//   clk_50           Main clock, the FSM's domain.
//   reset_n          Synchronous, active low. Tied high in the design; the
//                    power-up state comes from each register's initial value.
//   data_valid       One-cycle pulse from uart_rx.
//   received_byte    Received byte, valid the cycle after that pulse.
//   resp_ack         klv_packer took the response (clk domain).
//   pwm_enable       PWM switches, straight from the pins. Synchronised here.
//   telem_run        Telemetry running, register 0x01.
//   telem_sel        Signal mask, register 0x02, clk domain.
//   telem_drops      Rows dropped by the sequencer, loop domain.
//   resp_packet      The complete KLV response packet.
//   resp_req         A response is waiting (clk_50 domain).
//   control_config   Register 0x00, synchronised to the clk domain.
//   i_sc_ref         Supercapacitor current reference.
//   i_bat_ref        Battery current reference.
//   v_sc_ref         Supercapacitor voltage reference.
//   v_bus_ref        Bus voltage reference, rate limited.
//   lambda_sc        Register 0x20, sfix32_En12.
//   alpha_sc         Register 0x21, sfix32_En12.
//   lambda_bat       Register 0x22, sfix32_En12.
//   alpha_bat        Register 0x23, sfix32_En12.
//   *_live           The gains in use, from the loop domain.

`timescale 1ns / 1ps

module uart_rx_decoder #(
    // Power-up gains, sfix32_En12, for the pure-current surface without
    // decoupling, which is the mode the board starts in. Parameters rather
    // than localparams because the ports use them as initial values and a
    // testbench may want to start elsewhere.
    //
    // These come from the bench gain sweep of 2026-09-15 (see README.md), four
    // pairs inside one 30 s capture, so the comparison is at equal bitstream
    // and operating point, seconds apart. It measured ripple linear in alpha:
    // at alpha = 100, three quarters of the ripple is made by the integral
    // term itself, 0.2226 A of deviation on a 0.5 A reference against 0.0112 A
    // at alpha = 1.
    //
    // What alpha actually buys is startup: the integrator has to climb from
    // zero to the equilibrium duty, which takes d_eq/alpha seconds, here
    // 0.36/2 = 180 ms. Below 2 the ripple stops falling and startup stretches
    // to 700 ms, so there is no reason to go lower.
    //
    // Lambda is 0.01 because that is where the other half ends up: 0.05 to
    // 0.02 at fixed alpha dropped the ripple 5.1x.
    parameter signed [31:0] GAIN_LAMBDA_RST = 32'h00000029,  //  0.01 (41/4096)
    parameter signed [31:0] GAIN_ALPHA_RST  = 32'h00002000   //  2.0  (8192/4096)
) (
    input  wire        clk                   ,
    input  wire        clk_50                ,
    input  wire        reset_n               ,
    input  wire        data_valid            ,
    input  wire [ 7:0] received_byte         ,
    input  wire        resp_ack              ,
    input  wire [ 1:0] pwm_enable            ,
    input  wire [31:0] lambda_sc_live        ,
    input  wire [31:0] alpha_sc_live         ,
    input  wire [31:0] lambda_bat_live       ,
    input  wire [31:0] alpha_bat_live        ,
    input  wire [15:0] telem_drops           ,
    output reg         telem_run      =  1'b0,
    output reg  [12:0] telem_sel      = 13'b0,
    output wire [95:0] resp_packet           ,
    output reg         resp_req       =  1'b0,
    output reg  [15:0] control_config = 16'b0,
    output reg  [31:0] i_sc_ref       = 32'b0,
    output reg  [31:0] i_bat_ref      = 32'b0,
    output reg  [31:0] v_sc_ref       = 32'b0,
    output reg  [31:0] v_bus_ref      = 32'b0,
    output reg  [31:0] lambda_sc      = GAIN_LAMBDA_RST,
    output reg  [31:0] alpha_sc       = GAIN_ALPHA_RST ,
    output reg  [31:0] lambda_bat     = GAIN_LAMBDA_RST,
    output reg  [31:0] alpha_bat      = GAIN_ALPHA_RST
);

  //------------------------------------------------------------------
  // Protocol constants
  //------------------------------------------------------------------
  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;  // applied exactly as asked
  localparam [7:0] ST_BAD_ADDR  = 8'h01;  // no such register
  localparam [7:0] ST_READ_ONLY = 8'h02;  // write to a read-only register
  localparam [7:0] ST_BAD_OP    = 8'h03;  // unknown operation
  localparam [7:0] ST_RANGE     = 8'h04;  // value out of range
  localparam [7:0] ST_BUSY      = 8'h05;  // register cannot be changed now

  localparam [7:0] REG_CONFIG    = 8'h00;
  localparam [7:0] REG_STREAM    = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_TELEM_DRP = 8'h04;
  localparam [7:0] REG_I_SC_REF  = 8'h10;
  localparam [7:0] REG_I_BAT_REF = 8'h11;
  localparam [7:0] REG_V_SC_REF  = 8'h12;
  localparam [7:0] REG_V_BUS_REF = 8'h13;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_ALPHA_SC  = 8'h21;
  localparam [7:0] REG_LAMBDA_BT = 8'h22;
  localparam [7:0] REG_ALPHA_BT  = 8'h23;
  localparam [7:0] REG_LAM_SC_L  = 8'h24;
  localparam [7:0] REG_ALP_SC_L  = 8'h25;
  localparam [7:0] REG_LAM_BT_L  = 8'h26;
  localparam [7:0] REG_ALP_BT_L  = 8'h27;
  localparam [7:0] REG_STATUS    = 8'h70;

  //------------------------------------------------------------------
  // Receive FSM states (clk_50 domain)
  //------------------------------------------------------------------
  // uart_rx holds data_valid high for one cycle and updates received_byte at
  // the end of it, so each byte takes two states: one waits for the pulse, the
  // other reads the data as the pulse falls.
  localparam [3:0] S_IDLE      = 4'd0;  // waiting for the sync byte
  localparam [3:0] S_SYNC_TAKE = 4'd1;  // reading a possible sync byte
  localparam [3:0] S_BYTE_WAIT = 4'd2;  // waiting for the next frame byte
  localparam [3:0] S_BYTE_TAKE = 4'd3;  // reading that byte
  localparam [3:0] S_EXEC      = 4'd4;  // CRC checked: apply and set the status
  localparam [3:0] S_CRC_FEED  = 4'd5;  // computing the response CRC
  localparam [3:0] S_CRC_DONE  = 4'd6;  // one cycle for the CRC to register
  localparam [3:0] S_RESP_WAIT = 4'd7;  // waiting for the packer to take it
  localparam [3:0] S_RESP_DROP = 4'd8;  // waiting for the acknowledgement to fall

  // Indices of the eight bytes after the sync byte.
  localparam [2:0] IDX_OP     = 3'd0;
  localparam [2:0] IDX_ADDR   = 3'd1;
  localparam [2:0] IDX_V3     = 3'd2;
  localparam [2:0] IDX_V0     = 3'd5;
  localparam [2:0] IDX_CRC_LO = 3'd6;
  localparam [2:0] IDX_CRC_HI = 3'd7;

  // Longest gap allowed between bytes of a frame.
  //
  // A byte takes ~11 us on the wire at 921600 baud, but that does not bound
  // the gap between bytes: the host sends them in separate USB transactions
  // and the serial adapter holds each one between 1 and 16 ms. A 1 ms timeout
  // aborted every legitimate transfer. No real transfer reaches 100 ms, and it
  // still frees the FSM promptly on a truncated frame.
  //
  // The same timeout watches the packer's acknowledgement. It is orders of
  // magnitude too long there, since the response is taken in under 300 us, but
  // it stops a stuck packer leaving reception dead.
  localparam [22:0] BYTE_TIMEOUT = 23'd5000000;  // 100 ms at 50 MHz

  //------------------------------------------------------------------
  // FSM registers (clk_50 domain)
  //------------------------------------------------------------------
  // With communication always enabled the reset branch never runs in normal
  // operation, so every register needs an explicit initial value: that is what
  // it takes from the bitstream when the FPGA starts.
  reg [ 3:0] state       =  4'd0;
  reg [ 2:0] byte_idx    =  3'd0;
  reg [ 7:0] frame_op    =  8'b0;
  reg [ 7:0] frame_addr  =  8'b0;
  reg [31:0] frame_value = 32'b0;
  reg [15:0] frame_crc   = 16'b0;  // the one that came in the frame
  reg [22:0] byte_timer  = 23'b0;

  reg [ 7:0] resp_status =  8'b0;
  reg [31:0] resp_value  = 32'b0;
  reg [ 3:0] resp_idx    =  4'd0;
  reg [15:0] resp_crc    = 16'b0;

  // The register bank, in the clk_50 domain. References and configuration are
  // copied to the clk domain with the toggles below; reads are answered from
  // here and cross nothing.
  reg [31:0] cfg_flags = 32'b0;
  // Shadow of the telemetry mask. Crosses to the loop domain with its own
  // toggle: the sequencer has to see all thirteen bits at once or it would
  // build a row with one plan and measure it with another.
  reg [12:0] Telem_sel = 13'b0;
  // Shadow of the run bit, to answer a read of 0x01 without crossing. The
  // output to the loop is its synchronised copy, below.
  reg        Telem_run = 1'b0;
  reg [31:0] I_sc_ref  = 32'b0;
  reg [31:0] I_bat_ref = 32'b0;
  reg [31:0] V_sc_ref  = 32'b0;
  reg [31:0] V_bus_ref = 32'b0;

  // Shadows of the gains, in the clk_50 domain. They cross to the loop with
  // gain_toggle, like the references with theirs.
  reg [31:0] Lambda_sc  = GAIN_LAMBDA_RST;
  reg [31:0] Alpha_sc   = GAIN_ALPHA_RST ;
  reg [31:0] Lambda_bat = GAIN_LAMBDA_RST;
  reg [31:0] Alpha_bat  = GAIN_ALPHA_RST ;

  //------------------------------------------------------------------
  // Gains in use, from the loop domain to clk_50
  //------------------------------------------------------------------
  // The same toggle scheme as the references, the other way round. The loop
  // copies all four at once and only then flips the toggle, so by the time the
  // far side sees the edge the four words have been still for a while. Two
  // flip-flops per bit over 128 bits with no toggle would let a word be read
  // split between two values.
  //
  // One copy per millisecond is plenty: the fastest read the host can ask for
  // takes about a hundred microseconds round trip, and what is being watched
  // is a gain that evolves on the scale of load transitions.
  reg [ 7:0] mon_div    = 8'b0;
  reg        mon_toggle = 1'b0;
  reg [31:0] mon_lam_sc = 32'b0;
  reg [31:0] mon_alp_sc = 32'b0;
  reg [31:0] mon_lam_bt = 32'b0;
  reg [31:0] mon_alp_bt = 32'b0;
  // The dropped-row counter travels with the gains on the same toggle. It is
  // read once at the end of an export, so a millisecond of lag means nothing;
  // what matters is that it is not read torn.
  reg [15:0] mon_drops  = 16'b0;

  always @(posedge clk) begin
    mon_div <= mon_div + 8'd1;
    if (mon_div == 8'd0) begin
      mon_lam_sc <= lambda_sc_live ;
      mon_alp_sc <= alpha_sc_live  ;
      mon_lam_bt <= lambda_bat_live;
      mon_alp_bt <= alpha_bat_live ;
      mon_drops  <= telem_drops    ;
      mon_toggle <= ~mon_toggle    ;
    end
  end

  reg        mon_tog_meta = 1'b0;
  reg        mon_tog_sync = 1'b0;
  reg        mon_tog_prev = 1'b0;
  reg [31:0] live_lam_sc  = 32'b0;
  reg [31:0] live_alp_sc  = 32'b0;
  reg [31:0] live_lam_bt  = 32'b0;
  reg [31:0] live_alp_bt  = 32'b0;
  reg [15:0] live_drops   = 16'b0;

  always @(posedge clk_50) begin
    mon_tog_meta <= mon_toggle  ;
    mon_tog_sync <= mon_tog_meta;
    mon_tog_prev <= mon_tog_sync;
    if (mon_tog_sync ^ mon_tog_prev) begin
      live_lam_sc <= mon_lam_sc;
      live_alp_sc <= mon_alp_sc;
      live_lam_bt <= mon_lam_bt;
      live_alp_bt <= mon_alp_bt;
      live_drops  <= mon_drops ;
    end
  end

  // The in-use gain matching an address.
  function [31:0] live_of;
    input [7:0] addr;
    begin
      case (addr)
        REG_LAM_SC_L: live_of = live_lam_sc;
        REG_ALP_SC_L: live_of = live_alp_sc;
        REG_LAM_BT_L: live_of = live_lam_bt;
        default     : live_of = live_alp_bt;
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // PWM switch synchronisation (clk_50 domain)
  //------------------------------------------------------------------
  // Two flip-flops against metastability. The status word is combinational
  // from the second stage, so a read of 0x70 answers with the value from the
  // cycle the FSM reaches S_EXEC.
  reg [1:0] pwm_enable_meta = 2'b0;
  reg [1:0] pwm_enable_sync = 2'b0;

  always @(posedge clk_50) begin
    pwm_enable_meta <= pwm_enable     ;
    pwm_enable_sync <= pwm_enable_meta;
  end

  wire [31:0] status_word = {30'b0, pwm_enable_sync};

  //------------------------------------------------------------------
  // Sample divider, for register 0x03
  //------------------------------------------------------------------
  // A second instance of the combinational module the sequencer uses, fed here
  // from this domain's shadow. The divider is not crossed back, it is
  // recomputed: two instances of the same module cannot disagree, and a
  // disagreement would mean the host building its time axis with a period the
  // board is not using, with nothing in the data to show it. The synthesiser
  // keeps only the div logic; the rest of the plan has no load here.
  //
  // The result is registered before the register bank sees it. Without that,
  // the planner's whole thirteen-stage chain fell between Telem_sel and
  // resp_value inside one clk_50 cycle, with the bank's read mux on top, and
  // was the critical path of the design at -0.179 ns.
  //
  // Registering costs no useful latency: Telem_sel only changes when the host
  // writes 0x02, and the read of 0x03 arrives in a separate frame about 98 us
  // later.
  wire [ 7:0] telem_div_c;
  reg  [ 7:0] telem_div = 8'd0;

  always @(posedge clk_50) telem_div <= telem_div_c;

  telemetry_planner PLANNER_RO_INST (
      .sel        (Telem_sel),
      .n_words    (         ),
      .n_chunks   (         ),
      .n_bytes    (         ),
      .chunk_first(         ),
      .chunk_words(         ),
      .word_pos   (         ),
      .wide       (         ),
      .div        (telem_div_c)
  );

  // The shadow gain matching an address. Exists so the read and the sign
  // rejection do not repeat the same case twice.
  function [31:0] gain_of;
    input [7:0] addr;
    begin
      case (addr)
        REG_LAMBDA_SC: gain_of = Lambda_sc ;
        REG_ALPHA_SC : gain_of = Alpha_sc  ;
        REG_LAMBDA_BT: gain_of = Lambda_bat;
        default      : gain_of = Alpha_bat ;
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // Receive CRC
  //------------------------------------------------------------------
  // Fed with the sync byte and the six bytes OP..V0. The two CRC bytes at the
  // end are not part of the calculation; they are what it is compared with.
  wire        rx_crc_take;
  wire        rx_crc_init;
  wire [15:0] rx_crc     ;

  assign rx_crc_init = (state == S_SYNC_TAKE) && !data_valid && (received_byte == SYNC);
  assign rx_crc_take = rx_crc_init ||
                       ((state == S_BYTE_TAKE) && !data_valid && (byte_idx <= IDX_V0));

  crc16 RX_CRC_INST (
      .clk       (clk_50       ),
      .init      (rx_crc_init  ),
      .data_valid(rx_crc_take  ),
      .data_in   (received_byte),
      .crc       (rx_crc       )
  );

  //------------------------------------------------------------------
  // Response CRC
  //------------------------------------------------------------------
  // The packet's ten bytes before the CRC, one per cycle. The selector is
  // combinational on the index, so the packet needs no separate register:
  // resp_packet concatenates it directly.
  reg  [ 7:0] resp_byte_c;
  wire        tx_crc_init;
  wire        tx_crc_take;
  wire [15:0] tx_crc     ;

  always @(*) begin
    case (resp_idx)
      4'd0   : resp_byte_c = 8'hFF            ;
      4'd1   : resp_byte_c = 8'h4A            ;  // clave 4, longitud 10
      4'd2   : resp_byte_c = frame_op         ;
      4'd3   : resp_byte_c = resp_status      ;
      4'd4   : resp_byte_c = 8'h00            ;  // ADDR_H
      4'd5   : resp_byte_c = frame_addr       ;  // ADDR_L
      4'd6   : resp_byte_c = resp_value[31:24];
      4'd7   : resp_byte_c = resp_value[23:16];
      4'd8   : resp_byte_c = resp_value[15: 8];
      default: resp_byte_c = resp_value[ 7: 0];
    endcase
  end

  assign tx_crc_init = (state == S_CRC_FEED) && (resp_idx == 4'd0);
  assign tx_crc_take = (state == S_CRC_FEED);

  crc16 TX_CRC_INST (
      .clk       (clk_50     ),
      .init      (tx_crc_init),
      .data_valid(tx_crc_take),
      .data_in   (resp_byte_c),
      .crc       (tx_crc     )
  );

  // The CRC goes least significant byte first, as in the command frame and in
  // Modbus.
  assign resp_packet = {8'hFF, 8'h4A, frame_op, resp_status,
                        8'h00, frame_addr, resp_value,
                        resp_crc[7:0], resp_crc[15:8]};

  //------------------------------------------------------------------
  // Packer acknowledgement, crossed into the clk_50 domain
  //------------------------------------------------------------------
  reg ack_meta = 1'b0;
  reg ack_sync = 1'b0;

  always @(posedge clk_50) begin
    ack_meta <= resp_ack;
    ack_sync <= ack_meta;
  end

  //------------------------------------------------------------------
  // Domain crossing toggles, towards clk
  //------------------------------------------------------------------
  // The FSM flips a toggle bit when it finishes writing. That single bit
  // crosses through two flip-flops and the resulting edge triggers the load.
  // By the time the edge is detected the data has been unchanged for at least
  // two clk cycles, about 8 us or 400 clk_50 cycles, so it cannot be read
  // torn.
  reg  ref_toggle   = 1'b0;
  reg  cfg_toggle   = 1'b0;
  reg  gain_toggle  = 1'b0;
  reg  ref_tog_meta = 1'b0;
  reg  ref_tog_sync = 1'b0;
  reg  ref_tog_prev = 1'b0;
  reg  cfg_tog_meta = 1'b0;
  reg  cfg_tog_sync = 1'b0;
  reg  cfg_tog_prev = 1'b0;
  reg  gan_tog_meta = 1'b0;
  reg  gan_tog_sync = 1'b0;
  reg  gan_tog_prev = 1'b0;
  reg  sel_toggle   = 1'b0;
  reg  sel_tog_meta = 1'b0;
  reg  sel_tog_sync = 1'b0;
  reg  sel_tog_prev = 1'b0;
  reg  run_meta     = 1'b0;
  wire pe                 ;  // reference load pulse, one clk cycle

  // Ramp logic (clk domain)
  reg [ 7:0] count      = 0                ;
  reg        change_ref = 1'b0             ;
  reg [31:0] step       = 0.001 * (2 ** 20);  // 200*0.000005

  //------------------------------------------------------------------
  // Receive FSM (clk_50 domain)
  //------------------------------------------------------------------
  always @(posedge clk_50) begin
    if (!reset_n) begin
      // Without this reset the FSM would have no way out of a waiting state:
      // a truncated frame would leave it waiting for bytes that never come.
      // The timeout covers the same case in normal operation, where this
      // branch never runs.
      state       <=  4'd0;
      byte_idx    <=  3'd0;
      byte_timer  <= 23'b0;
      resp_req    <=  1'b0;
      Telem_run   <=  1'b0;
      Telem_sel   <= 13'b0;
      cfg_flags   <= 32'b0;
      frame_op    <=  8'b0;
      frame_addr  <=  8'b0;
      frame_value <= 32'b0;
      frame_crc   <= 16'b0;
      resp_status <=  8'b0;
      resp_value  <= 32'b0;
      resp_idx    <=  4'd0;
      resp_crc    <= 16'b0;
    end else if ((state == S_BYTE_WAIT || state == S_RESP_WAIT ||
                  state == S_RESP_DROP) && byte_timer >= BYTE_TIMEOUT) begin
      // Truncated frame, or a packer that never acknowledges: give up and go
      // back to waiting for a sync byte. A half frame is never applied,
      // because applying happens last and only with the CRC checked.
      state      <=  4'd0;
      byte_idx   <=  3'd0;
      byte_timer <= 23'b0;
      resp_req   <=  1'b0;
    end else begin
      // The timer runs while waiting and restarts on every byte.
      if (state == S_BYTE_WAIT || state == S_RESP_WAIT || state == S_RESP_DROP)
        byte_timer <= (data_valid) ? 23'b0 : byte_timer + 23'd1;
      else byte_timer <= 23'b0;

      case (state)
        //--------------------------------------------------------------
        S_IDLE: begin
          if (data_valid) state <= S_SYNC_TAKE;
        end

        // A byte that is not the sync byte is discarded. That is the normal
        // case when something couples noise into RX, and also the leftover
        // bytes of a frame that failed its CRC.
        S_SYNC_TAKE: begin
          if (!data_valid) begin
            if (received_byte == SYNC) begin
              byte_idx <= 3'd0       ;
              state    <= S_BYTE_WAIT;
            end else state <= S_IDLE;
          end
        end

        //--------------------------------------------------------------
        S_BYTE_WAIT: begin
          if (data_valid) state <= S_BYTE_TAKE;
        end

        S_BYTE_TAKE: begin
          if (!data_valid) begin
            case (byte_idx)
              IDX_OP    : frame_op        <= received_byte;
              IDX_ADDR  : frame_addr      <= received_byte;
              IDX_CRC_LO: frame_crc[ 7:0] <= received_byte;
              IDX_CRC_HI: frame_crc[15:8] <= received_byte;
              default   : frame_value[31 - 8*(byte_idx - IDX_V3)-:8] <= received_byte;
            endcase

            if (byte_idx == IDX_CRC_HI) state <= S_EXEC;
            else begin
              byte_idx <= byte_idx + 3'd1;
              state    <= S_BYTE_WAIT    ;
            end
          end
        end

        //--------------------------------------------------------------
        // Complete frame. frame_crc[15:8] was assigned on the same edge that
        // brought the FSM here, so it is already available.
        S_EXEC: begin
          if (rx_crc != frame_crc) begin
            // Bad CRC: nothing is applied and nothing is answered.
            state <= S_IDLE;
          end else begin
            resp_idx <= 4'd0      ;
            state    <= S_CRC_FEED;

            if (frame_op == OP_WRITE) begin
              case (frame_addr)
                REG_CONFIG: begin
                  // Only sixteen bits are real. The masked value is stored
                  // and echoed, so the host sees what was kept.
                  cfg_flags   <= {16'b0, frame_value[15:0]};
                  cfg_toggle  <= ~cfg_toggle               ;
                  resp_value  <= {16'b0, frame_value[15:0]};
                  resp_status <= ST_OK                     ;
                end
                REG_STREAM: begin
                  // Run or stop, nothing else. Any transmission mode is now
                  // a mask written to 0x02.
                  if (frame_value > 32'd1) begin
                    resp_value  <= {31'b0, Telem_run};
                    resp_status <= ST_RANGE          ;
                  end else begin
                    Telem_run   <= frame_value[0]         ;
                    resp_value  <= {31'b0, frame_value[0]};
                    resp_status <= ST_OK                  ;
                  end
                end
                REG_TELEM_SEL: begin
                  // Only thirteen bits exist. The masked value is stored and
                  // echoed, so a selection that does not fit comes back
                  // visibly changed rather than silently trimmed.
                  //
                  // Not touched while telemetry is running: the sequencer is
                  // building rows to this plan, and changing it midway would
                  // give the host one row of one length and the next of
                  // another with no way to notice. Stop first.
                  if (Telem_run) begin
                    resp_value  <= {19'b0, Telem_sel};
                    resp_status <= ST_BUSY           ;
                  end else begin
                    Telem_sel   <= frame_value[12:0]         ;
                    sel_toggle  <= ~sel_toggle               ;
                    resp_value  <= {19'b0, frame_value[12:0]};
                    resp_status <= ST_OK                     ;
                  end
                end
                REG_TELEM_DIV: begin
                  // The board decides the sampling period from the
                  // selection. Letting the host set it would let it choose a
                  // rate that does not fit on the wire.
                  resp_value  <= {24'b0, telem_div};
                  resp_status <= ST_READ_ONLY      ;
                end
                REG_TELEM_DRP: begin
                  resp_value  <= {16'b0, live_drops};
                  resp_status <= ST_READ_ONLY       ;
                end
                REG_I_SC_REF: begin
                  I_sc_ref    <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_I_BAT_REF: begin
                  I_bat_ref   <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_V_SC_REF: begin
                  V_sc_ref    <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_V_BUS_REF: begin
                  // The target is echoed, not the ramp's instantaneous
                  // value: that is what ended up in the register. The ramp
                  // belongs to the clk domain and moves every loop cycle.
                  V_bus_ref   <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                // The four gains are treated identically, so one branch
                // covers them: the low address bits pick which one is
                // written, and the sign rejection is shared.
                REG_LAMBDA_SC, REG_ALPHA_SC, REG_LAMBDA_BT, REG_ALPHA_BT: begin
                  if (frame_value[31]) begin
                    // Negative: both super-twisting gains are positive by
                    // construction. A flipped sign does not give worse
                    // control, it gives control that pushes the wrong way off
                    // the sliding surface.
                    resp_value  <= gain_of(frame_addr);
                    resp_status <= ST_RANGE           ;
                  end else begin
                    case (frame_addr)
                      REG_LAMBDA_SC: Lambda_sc  <= frame_value;
                      REG_ALPHA_SC : Alpha_sc   <= frame_value;
                      REG_LAMBDA_BT: Lambda_bat <= frame_value;
                      default      : Alpha_bat  <= frame_value;
                    endcase
                    gain_toggle <= ~gain_toggle;
                    resp_value  <= frame_value ;
                    resp_status <= ST_OK       ;
                  end
                end
                REG_LAM_SC_L, REG_ALP_SC_L, REG_LAM_BT_L, REG_ALP_BT_L: begin
                  // What the control is using is not written: write 0x20, or
                  // turn the adaptive law on.
                  resp_value  <= live_of(frame_addr);
                  resp_status <= ST_READ_ONLY       ;
                end
                REG_STATUS: begin
                  resp_value  <= status_word ;
                  resp_status <= ST_READ_ONLY;
                end
                default: begin
                  resp_value  <= 32'b0      ;
                  resp_status <= ST_BAD_ADDR;
                end
              endcase
            end else if (frame_op == OP_READ) begin
              case (frame_addr)
                REG_CONFIG: begin
                  resp_value  <= cfg_flags;
                  resp_status <= ST_OK    ;
                end
                REG_STREAM: begin
                  resp_value  <= {31'b0, Telem_run};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_SEL: begin
                  resp_value  <= {19'b0, Telem_sel};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_DIV: begin
                  resp_value  <= {24'b0, telem_div};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_DRP: begin
                  resp_value  <= {16'b0, live_drops};
                  resp_status <= ST_OK              ;
                end
                REG_I_SC_REF: begin
                  resp_value  <= I_sc_ref;
                  resp_status <= ST_OK   ;
                end
                REG_I_BAT_REF: begin
                  resp_value  <= I_bat_ref;
                  resp_status <= ST_OK    ;
                end
                REG_V_SC_REF: begin
                  resp_value  <= V_sc_ref;
                  resp_status <= ST_OK   ;
                end
                REG_V_BUS_REF: begin
                  resp_value  <= V_bus_ref;
                  resp_status <= ST_OK    ;
                end
                REG_LAMBDA_SC, REG_ALPHA_SC, REG_LAMBDA_BT, REG_ALPHA_BT: begin
                  resp_value  <= gain_of(frame_addr);
                  resp_status <= ST_OK              ;
                end
                REG_LAM_SC_L, REG_ALP_SC_L, REG_LAM_BT_L, REG_ALP_BT_L: begin
                  resp_value  <= live_of(frame_addr);
                  resp_status <= ST_OK              ;
                end
                REG_STATUS: begin
                  resp_value  <= status_word;
                  resp_status <= ST_OK      ;
                end
                default: begin
                  resp_value  <= 32'b0      ;
                  resp_status <= ST_BAD_ADDR;
                end
              endcase
            end else begin
              resp_value  <= 32'b0    ;
              resp_status <= ST_BAD_OP;
            end
          end
        end

        //--------------------------------------------------------------
        // Ten bytes, one per cycle, into the CRC accumulator.
        S_CRC_FEED: begin
          if (resp_idx == 4'd9) state <= S_CRC_DONE;
          else resp_idx <= resp_idx + 4'd1;
        end

        // The CRC registers one cycle after the last byte.
        S_CRC_DONE: begin
          resp_crc <= tx_crc     ;
          resp_req <= 1'b1       ;
          state    <= S_RESP_WAIT;
        end

        //--------------------------------------------------------------
        // Four-phase handshake with the packer. resp_packet stays still for
        // the whole wait, so the other domain samples it safely: the only
        // thing crossing as an edge is resp_req.
        S_RESP_WAIT: begin
          if (ack_sync) begin
            resp_req <= 1'b0       ;
            state    <= S_RESP_DROP;
          end
        end

        S_RESP_DROP: begin
          if (!ack_sync) state <= S_IDLE;
        end

        default: state <= S_IDLE;
      endcase
    end
  end

  //------------------------------------------------------------------
  // Domain crossing and application of what was received (clk domain)
  //------------------------------------------------------------------

  // This assumes at least two clk cycles between two complete writes. If two
  // toggles flipped inside one cycle the bit would return to its previous
  // value and there would be no edge to detect. A whole frame is nine bytes,
  // about 98 us at 921600 baud, more than twenty times the clk period, so it
  // cannot happen over the UART.
  always @(posedge clk) begin
    ref_tog_meta <= ref_toggle  ;
    ref_tog_sync <= ref_tog_meta;
    ref_tog_prev <= ref_tog_sync;
    cfg_tog_meta <= cfg_toggle  ;
    cfg_tog_sync <= cfg_tog_meta;
    cfg_tog_prev <= cfg_tog_sync;
    gan_tog_meta <= gain_toggle ;
    gan_tog_sync <= gan_tog_meta;
    gan_tog_prev <= gan_tog_sync;
    sel_tog_meta <= sel_toggle  ;
    sel_tog_sync <= sel_tog_meta;
    sel_tog_prev <= sel_tog_sync;

    // The run bit is one bit, so it cannot be read torn and needs no toggle:
    // two flip-flops are enough. It still arrives after the mask, which is
    // what matters, since a whole frame separates the two writes.
    if (~reset_n) begin
      run_meta  <= 1'b0;
      telem_run <= 1'b0;
    end else begin
      run_meta  <= Telem_run;
      telem_run <= run_meta ;
    end

    if (~reset_n) telem_sel <= 13'b0;
    else if (sel_tog_sync ^ sel_tog_prev) telem_sel <= Telem_sel;

    // The gains load together on their own toggle edge. All four even when
    // only one was written: the other three copy onto themselves, which is no
    // change.
    if (~reset_n) begin
      lambda_sc  <= GAIN_LAMBDA_RST;
      alpha_sc   <= GAIN_ALPHA_RST ;
      lambda_bat <= GAIN_LAMBDA_RST;
      alpha_bat  <= GAIN_ALPHA_RST ;
    end else if (gan_tog_sync ^ gan_tog_prev) begin
      lambda_sc  <= Lambda_sc ;
      alpha_sc   <= Alpha_sc  ;
      lambda_bat <= Lambda_bat;
      alpha_bat  <= Alpha_bat ;
    end

    // The configuration copies on its own toggle edge, so a reference write
    // does not resample it or the other way round.
    //
    // Reset is handled here and not in the clk_50 domain because this is the
    // register the control sees: clearing only cfg_flags would leave the
    // output delivering the old value until the next write.
    if (~reset_n) control_config <= 16'b0;
    else if (cfg_tog_sync ^ cfg_tog_prev) control_config <= cfg_flags[15:0];
  end

  // An edge either way on the toggle bit means a new reference.
  assign pe = ref_tog_sync ^ ref_tog_prev;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_ref  <= 32'b0;
      i_bat_ref <= 32'b0;
      v_sc_ref  <= 32'b0;
      v_bus_ref <= 32'b0;
    end else if (pe) begin
      i_sc_ref   <= I_sc_ref ;
      i_bat_ref  <= I_bat_ref;
      v_sc_ref   <= V_sc_ref ;
      change_ref <= 1'b1     ;
      count      <= 8'b0     ;
    end else if (change_ref) begin
      // Bus reference ramp: approaches the target one step per loop cycle
      // rather than jumping, so the converter is never asked for a voltage
      // step. It rate-limits this reference and no other.
      if (v_bus_ref - V_bus_ref < step || V_bus_ref - v_bus_ref < step) begin
        v_bus_ref  <= V_bus_ref;
        change_ref <= 1'b0     ;
      end else if ((V_bus_ref - v_bus_ref > step) && (v_bus_ref < V_bus_ref)) begin
        v_bus_ref <= v_bus_ref + step;
        count     <= count     + 8'b1;
      end else if ((v_bus_ref - V_bus_ref > step) && (v_bus_ref > V_bus_ref)) begin
        v_bus_ref <= v_bus_ref - step;
        count     <= count     + 8'b1;
      end else begin
        change_ref <= 1'b0;
      end
    end
  end

endmodule
