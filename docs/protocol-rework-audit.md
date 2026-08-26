# Audit of `protocol-rework.md`

> Status: acted on, 2026-08-26. Points 1, 2, 3, 4 and 6 are implemented. Point
> 5 is implemented except for the boot counter, which has nothing to count
> while the communication subsystem's reset is tied high — see the note at the
> top of `protocol-rework.md`. The sequence number suggested under point 1 was
> not added: the alternative offered there, one outstanding transaction at a
> time, is what the host does.

## Overall assessment

The proposal is directionally sound and should be adopted. Keeping the existing board-to-PC KLV telemetry while replacing the unframed PC-to-board commands with fixed-length, addressed frames is a good fit for this system. The reasoning for not using Modbus RTU is also convincing: unsolicited high-rate telemetry does not fit Modbus's request-response model.

The proposed protocol should, however, be completed in the following areas before implementation.

## Required changes

### 1. Add acknowledgement of writes

CRC validation only tells the FPGA that a received frame is intact. It does not tell the GUI whether the frame arrived, whether its address was valid, or whether the requested value was applied.

Every write should therefore produce an ACK or NACK containing at least:

- the operation;
- the register address;
- a status code;
- the value actually applied.

A sequence number is preferable because it lets the GUI associate a response with a particular request and distinguish a delayed response from the latest command. If no sequence number is added, the GUI must permit only one outstanding transaction at a time.

The GUI should report a configuration as confirmed only after this response arrives. A successful call to `serial.write()` is not confirmation from the board.

### 2. Define CRC byte order unambiguously

The proposal specifies the fields as `CRC_H | CRC_L`, but a Modbus CRC using the reflected `0xA001` polynomial is normally transmitted low byte first. Either order will work if both implementations agree, but calling it a Modbus CRC while reversing its usual wire order is likely to cause an implementation mismatch.

The specification should state explicitly whether the low or high byte is sent first and include at least one test vector. For example, over:

```text
AA 01 00 00 00 00 04
```

the CRC value is `0x1811`. Conventional Modbus wire order is:

```text
11 18
```

If this protocol deliberately uses high-byte-first order, the transmitted bytes would instead be `18 11`, and the document should say so explicitly.

### 3. Define errors and read responses completely

The proposed register-read response carries an address and value but no result status. The specification must define the response to:

- an unknown address;
- a write to a read-only register;
- an unsupported operation;
- a value rejected because it is outside its allowed range;
- a valid value that the board clamps before applying.

The same response structure can serve reads, write acknowledgements and errors if it includes operation, status, address and applied value. Keeping its KLV payload length even is straightforward; for example, operation and status can occupy one byte each, followed by a two-byte address and a four-byte value.

### 4. Make legacy coexistence safe

The proposed migration allows framed and legacy commands to coexist. This needs more care than dispatching on the first byte.

If one byte is lost from a new frame, the receiver may consume the `0xAA` belonging to the next frame as the final byte of the damaged one. After the CRC failure, the remaining bytes of that next frame can have values in the legacy `0x00`-`0x0F` range and may be executed as old one-byte commands.

Safe alternatives are:

- perform a short coordinated firmware-and-GUI migration and then disable the legacy decoder;
- select the protocol version at build time;
- use an explicit version/handshake that puts the receiver into framed-only mode;
- or implement buffered, sliding resynchronization that retains possible `0xAA` starts after a CRC failure and never feeds bytes from a failed framed transaction into the legacy decoder.

Legacy compatibility should be temporary and should have a clearly defined removal point.

### 5. Add protocol and board-state identification

The GUI currently cannot distinguish a board running an old bitstream from one supporting the new register protocol. Add a read-only identification area containing, at minimum:

- protocol version;
- firmware/build identifier;
- supported feature or capability bits.

A boot counter or reset identifier would also let the GUI detect that the FPGA restarted. After such a restart, active control settings should require deliberate re-application rather than being silently reasserted by a periodic host timer.

### 6. Treat requested and confirmed state separately

Configuration readback should be part of the protocol, not inferred from GUI checkboxes. The host should keep separate values for:

- the configuration requested by the operator;
- the most recently confirmed configuration reported by the board.

This avoids displaying a loop as closed when a command was lost, rejected or applied by a different GUI session.

## Timing recommendation

The documentation and register map can be finalized immediately. Single-converter calibration may continue with the current protocol if the operator uses controlled procedures and keeps the physical PWM enables off while preparing commands.

The framed protocol, acknowledgement and configuration readback should be implemented before the full-active two-converter test. They should not be postponed until the Super-Twisting controller is reconnected: full-active PI operation already makes communication errors capable of changing two energized control cascades.

## Aspects to retain

The following parts of the proposal should remain:

- fixed-length PC-to-board frames;
- one register-addressing convention for configuration, references and stream selection;
- a CRC over every safety-relevant command;
- big-endian multi-byte values, matching the existing system;
- the existing KLV wire format for board-to-PC telemetry;
- physical, local PWM enables rather than software-controlled power-stage activation;
- a single authoritative protocol document shared by both repositories.
