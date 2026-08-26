# PC → board protocol rework — handoff

Status: **implemented, 2026-08-26.** Section 3 is now what the board and the
GUI actually do, with the additions the audit asked for
(`protocol-rework-audit.md`): a reply to every valid frame, statuses for the
refusals, and read-only identification registers. Section 1, "current state",
now describes the protocol that was *replaced* — it is kept because it is the
record of what the rework was for, not because it is still true.

Two deviations from what is written below, both deliberate:

- Reads no longer use KLV keys 12-15. A reference readback is a register read
  (0x10-0x13) answered on key 8 like everything else, so there is one
  addressing convention rather than two.
- The reply carries a CRC of its own, and the migration is a flag day rather
  than the coexistence described in section 4. See the audit's point 4.

The reset counter the audit asked for (its point 5) was **not** implemented.
`communication_subsystem`'s `reset_n` is tied to `1'b1` in `boost.v`, so the
decoder never sees a reset and there would be nothing to count. A power cycle
or a reprogram is what actually clears the configuration, and the GUI now
detects that by reading register 0x00 instead of assuming.

Two repositories move together:

- `boost-fw` — Verilog for a MAX 10 (DE10-Lite). Firmware side of the link.
- `hess-gui` — PyQt6 interface. Host side.

---

## 1. Current state

### 1.1 The link is two different protocols

The two directions are not symmetric and never were.

**Board → PC: KLV packets.** Works well, is validated, and **should not change.**

```
FF | (key << 4) | length | payload
```

- `FF` is the sync byte.
- The second byte packs the key in the high nibble and the payload length in
  the low nibble.
- Keys in use: `1`–`7` (measurement data), `12`–`15` (reference readback).
- Keys `8`–`11` are **free**.
- The 4-bit length field caps a payload at 15 bytes. `protocol.py` additionally
  rejects any payload that is odd or shorter than 2 bytes — payloads are whole
  16-bit words.
- Data payloads are raw 12-bit ADC counts (0–4095), big endian. The host
  applies calibration (`interfaz/calibration.py`).
- `v_bat` is reachable **only** through key 7 (`ALL`); it never got a key of its
  own because the 4-bit field ran out.

**PC → board: bare bytes, no framing at all.** No sync, no length, no checksum.

| bytes | meaning | total |
|---|---|---|
| `00`–`07` | streaming mode select (`00` = stop) | 1 |
| `08`–`0B` | write reference, 4 more bytes follow (big endian) | 5 |
| `0C`–`0F` | request one reference back | 1 |
| `1F` | write config register: address byte + 4 value bytes | 6 |

The decoder dispatches purely on the numeric value of the first byte
(`uart_rx_decoder.v`, state `WAIT_NEW_DATA`). Byte values outside the assigned
set are discarded.

### 1.2 Config registers (the most recent addition)

`0x1F | addr | v[31:24] | v[23:16] | v[15:8] | v[7:0]`

Only address `0x00` is implemented — the control configuration word. Its bits
map 1:1 onto `control_subsystem`'s `control_config` bus, deliberately, so that
neither side reorders anything:

| bit | meaning |
|---|---|
| 0 | reserved: PI/STC selector (ignored while `control_subsystem.USE_STC = 0`) |
| 1 | converter 1 cascade — bus voltage PI drives the SC current reference |
| 2 | converter 2 cascade — SC voltage PI drives the battery current reference |
| 3 | feedforward enable |
| 4–6 | unused |
| 7 | gain scheduling (bus voltage loop only; `pi_voltage` has no GS input) |

Host side: `interfaz/serial_protocol/commands.py`, `ControlFlag` and
`control_config_write()`.

### 1.3 Board controls after the switch rework

- `SW[0]`, `SW[1]` — PWM enables for converters 1 and 2. **Physical on purpose:**
  they energise the power stages and must not depend on software.
- `SW[9:7]` — 7-segment display selector. Placed at the far end from the PWM
  enables deliberately (frequently handled vs. never-touch-by-accident).
- `SW[6:2]`, `KEY[0]` — unused. Quartus will warn; that is expected.
- Comms enable is tied to `1'b1` in `boost.v`.
- Only `LEDR[7:6]` are used (PWM active). Everything else is driven to 0.

### 1.4 What is wrong with the PC → board direction

1. **No integrity checking of any kind.** No checksum, no parity, no
   acknowledgement. A corrupted reference write lands on a live converter and
   stays there. Compare with the other direction, which has a sync byte, a
   length field, range checks and packet-continuity checks.
2. **Two addressing conventions coexist.** Opcode `0B` means "write the bus
   voltage reference" — the target is baked into the opcode. Opcode `1F`
   separates the operation from its target. Both are defensible; having both is
   not.
3. **Command length is not derivable from the command.** 1, then 5, then 1,
   then 6 bytes. You need a lookup table to know where a command ends.
4. **The 0–15 opcode space is full**, which is what forced `0x1F` to exist.

---

## 2. Why not Modbus

The register *model* is a good fit and worth borrowing. The RTU *wire format*
is not, for one blocking reason and two frictions.

**Blocking — the telemetry is not a Modbus response.** Modbus is strictly
polled: master asks, slave answers, nothing unsolicited. This board free-runs
thousands of unrequested packets per second. A standard host library
(pymodbus, modbus-tk) sharing that wire will try to parse the telemetry stream
as responses and fail immediately. Writing a custom Modbus layer that ignores
unsolicited data throws away the only real benefit, which is the existing
tooling. Going Modbus-pure by polling for readings is not viable either: at
~7,700 samples/s, one round trip per sample is absurd.

**Friction — register width.** Modbus registers are 16-bit. Every value here is
32-bit fixed point, so each becomes two registers that must be written
atomically with function 16.

**Friction — RTU framing is delimited by 3.5 character times of line silence.**
Implementable at 50 MHz, but it replaces "no framing" with "timing-dependent
framing".

---

## 3. Proposal

Keep board → PC exactly as it is. Replace PC → board with **one fixed-length
frame and two operations.**

### 3.1 Frame

```
AA | OP | ADDR | V3 | V2 | V1 | V0 | CRC_H | CRC_L      (9 bytes, always)
```

| field | size | purpose |
|---|---|---|
| `SYNC` | 1 | Always `0xAA`. Marks the start of a frame so the receiver can recover alignment after lost bytes. Chosen as `0xAA` (`10101010`) because it is distinctive — unlike `0x00`/`0xFF` it cannot be produced by a stuck line — and because it differs from the telemetry sync `0xFF`, so a captured trace is unambiguous about direction. |
| `OP` | 1 | What to do. `0x01` = write register, `0x02` = read register. Room for more later. |
| `ADDR` | 1 | Which register. 256 available. |
| `VALUE` | 4 | Big endian, matching every other multi-byte value in the system. Ignored on a read. |
| `CRC16` | 2 | Over `SYNC`..`VALUE` inclusive. Mismatch ⇒ discard the whole frame. Use the Modbus polynomial (reflected `0xA001`, init `0xFFFF`) — well tested, and a table-free bit-serial implementation is ~15 lines of Verilog. |

Fixed length is a deliberate simplification over a length field: the FSM counts
to 9 and validates, with no length parsing and no ambiguity. A read wastes four
bytes; at ~92,600 bytes/s a frame is ~97 µs and these commands are rare.

### 3.2 Register map

```
0x00        control configuration word   (already implemented, see 1.2)
0x01        stream mode                  (0 = stop, 1-7 = current streaming modes)
0x10        i_sc_ref
0x11        i_bat_ref
0x12        v_sc_ref
0x13        v_bus_ref
0x20-0x2F   reserved: STC gains (alpha_sc, lambda_sc, alpha_bat, lambda_bat)
0x30-0x3F   reserved: PI gains
```

Streaming control becomes a register write. Starting a capture costs 9 bytes
instead of 1, which is irrelevant — it happens once per capture.

### 3.3 Read response

Reuse KLV on **free key 8**:

```
FF | 0x86 | ADDR_H | ADDR_L | V3 | V2 | V1 | V0
```

Payload is 6 bytes. It must be even and ≥2 (see 1.1), which is why the address
occupies two bytes rather than one.

### 3.4 What this fixes

- One frame shape instead of four.
- One addressing convention instead of two.
- Integrity checking on the direction that currently has none.
- Adding a writable parameter costs zero opcodes.

---

## 4. Migration plan

The decoder dispatches on the first byte, so the new protocol coexists with the
old one. `0xAA` does not collide with any assigned opcode (`0x00`–`0x0F`, `0x1F`).

1. **Firmware.** Add the `0xAA` path beside the existing opcodes. Both work.
   Nothing breaks; the board stays usable throughout.
2. **Host.** Move `hess-gui` (`commands.py`, `main_window.py`,
   `virtual_port.py`) and `tools/` to the new frame, one at a time.
3. **Cleanup.** Remove opcodes `0x00`–`0x0F` and `0x1F` once nothing sends them.

**Suggested timing: do this alongside the STC reconnection work**, not before.
That is when the controller select, the adaptive gain law and tunable gains get
added, so the register map is being touched anyway. Doing it earlier churns
working code for no immediate gain.

---

## 5. Constraints you must not rediscover the hard way

**Send every multi-byte command in a single `write()`.** The USB serial adapter
inserts 1–16 ms between separate USB transactions. Split a frame across two
writes and the board's inter-byte timeout may abort it. See the comment in
`main_window.load_reference()`.

**`BYTE_TIMEOUT` is 100 ms** (`5_000_000` cycles at 50 MHz), sized for exactly
that adapter latency. Any new multi-byte state must be added to both the abort
condition and the timer-run condition in `uart_rx_decoder.v`.

**Clock domains.** The RX FSM runs on `clk_50` (50 MHz). The control loop runs
on `loop_clk` (250 kHz, Ts = 4 µs) — about 200× slower.

**Never sample a multi-byte value directly across that boundary.** Use the
toggle handshake already in `uart_rx_decoder.v`: the FSM inverts a single bit
when a write completes, that one bit crosses two flip-flops, and its edge
triggers the load. By the time the edge is seen the data has been stable for
≥2 `loop_clk` cycles (~8 µs). This replaced the old KEY[0] button, where the
human delay was what accidentally guaranteed stability.

**`reset_n` is a one-cycle 20 ns pulse on KEY[1] *release*, not a level.**
`reset_controller.v` is an edge detector. Anything sampling it synchronously in
the `loop_clk` domain will almost certainly miss it (1-in-200 chance of landing
in the window). Do not use it as an enable. This is why the comms enable is
tied high and registers rely on bitstream initialisers instead.

**Fixed point is Q12.20** — multiply by `2**20`. `24.0 V` is `0x01800000`.

**`ARDUINO_IO[0]` has a weak pull-up** set in `boost.qsf`. It keeps an
unplugged RX line at idle so noise cannot be framed into bytes. Do not remove
it; the control configuration travels this wire.

**Line endings are mixed.** `boost.v`, `boost.qsf`,
`communication_subsystem.v` and `uart_rx_decoder.v` are CRLF; most other files
are LF. Preserve per file or diffs become unreadable.

**Bandwidth**, for sizing decisions (`CLKS_PER_BIT = 54` ⇒ ~925,900 baud,
8N1 ⇒ ~92,600 bytes/s):

| stream | packet | samples/s |
|---|---|---|
| key 7 (all five signals) | 12 B | ~7,700 |
| keys 5–6 (pairs) | 6 B | ~15,400 |
| keys 1–4 (single) | 4 B | ~23,100 |

Note the GUI only ever streams key 7. Keys 1–6 are fully plumbed on both sides
(`CALIBRATION_MAP`, `get_data_names()`, the virtual device) but nothing selects
them — a working feature with no UI, worth 3× the sample rate on one signal.

---

## 6. Testing notes

**Questa will not check out a licence over RDP.** The licence is node-locked and
FlexLM refuses uncounted licences inside a Terminal Services session
(`qwinsta` shows the active session as `rdp-tcp#0`). Run simulations from the
physical console session. The licence itself is fine.

`do tb/run_all.do` from the repo root runs all three phases.
`tb/phase_1/tb_uart_rx_decoder.v` is where the command decoding is tested; it
currently has 19 checks and its `send_config`/`wait_apply` tasks are the pattern
to copy for new command shapes.

**The GUI can be tested headless in WSL**, which has Python 3.14 with PyQt6 and
pyserial (the Windows Anaconda install has neither):

```
wsl -e bash -lc "cd /mnt/c/Users/Benjamin/Documents/GitHub/hess-gui && \
  QT_QPA_PLATFORM=offscreen PYTHONPATH=. python3 your_test.py"
```

`VirtualHessPort` (`interfaz/serial_protocol/virtual_port.py`) is a synthetic
board that speaks the real byte stream through the real framing code, so
protocol changes can be tested end to end with no hardware. **Any new command
must be taught to it**, or testing without a board silently stops covering that
path.

---

## 7. Also worth doing

There is **no protocol documentation** in either repository. The protocol is
currently described in four places that can and do drift:

- `interfaz/serial_protocol/commands.py` (docstring)
- `interfaz/serial_protocol/protocol.py` (docstring)
- `src/rtl/communication/uart/uart_rx_decoder.v` (header)
- `src/rtl/communication/klv/klv_packer.v` (header)

None is authoritative. A single `PROTOCOL.md` covering both directions, with
byte layouts and a worked example, is cheap and is arguably worth more than the
rework itself for making the system comprehensible. It also becomes the spec to
implement section 3 against.
