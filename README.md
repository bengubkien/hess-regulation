# boost-fw

FPGA firmware for a hybrid energy storage system: two boost converters, one on a
supercapacitor bank and one on a battery, sharing a DC bus. Runs on a DE10-Lite
(MAX 10). The host interface is a separate project, `hess-gui`.

Each converter has two selectable control laws — a cascaded PI and a
super-twisting sliding-mode controller (STC) — chosen at runtime over UART. The
board sends telemetry and receives references, gains and configuration as KLV
frames on the same link.

## Layout

| Path | What is in it |
|---|---|
| `src/top/boost.v` | Top level: ports, clocking, subsystem wiring |
| `src/rtl/acquisition/` | ADC front end (wraps the Qsys modular ADC) |
| `src/rtl/processing/` | Raw ADC counts to fixed-point volts and amps, plus IIR filtering |
| `src/rtl/control/` | PI and super-twisting loops, feedforward, decoupling |
| `src/rtl/communication/` | UART, CRC16, KLV framing, telemetry |
| `src/rtl/peripherals/` | PWM generation, seven-segment display |
| `src/rtl/utils/` | Reset controller, divider, square root |
| `tb/phase_1..3/` | Testbenches: leaf modules, controllers, subsystems |
| `ip/` | Qsys ADC system and the PLL |
| `constraints/boost.sdc` | Timing constraints |

Fixed-point convention: signals are `sfix32_En20` (32-bit signed, 20 fractional
bits) unless a comment says otherwise. Super-twisting gains are `sfix32_En12`.

Two clock domains, both from the PLL in `ip/clk_generator`: a 50 MHz domain for
the ADC and UART, and a 250 kHz control loop (4 us period).

## Building

Open `boost.qpf` in Quartus and compile, or:

```bash
quartus_sh --flow compile boost
```

The bitstream is not tracked. A stale committed `.sof` has caused a wrong
diagnosis before, so rebuild rather than trusting a file on disk.

## Simulation

Questa, from the project root:

```bash
vsim -c -do tb/run_all.do
```

Individual phases are `tb/phase_1/run_phase_1.do` and so on. Phase 1 is leaf
modules, phase 2 controllers against plant models, phase 3 subsystem
integration.

## Control configuration

`control_config` is written over UART to register 0x00. The board's switches
only enable the PWM outputs and pick what the display shows.

| Bit | Meaning |
|---|---|
| 0 | Controller: 0 = PI, 1 = super-twisting |
| 1, 2 | Cascade enable, converter 1 and 2 (0 = current reference comes from the host) |
| 3 | Feedforward enable |
| 4, 5 | Adaptive gain law, converter 1 and 2 |
| 7 | Gain scheduling enable |
| 8, 9 | Cross surface, converter 1 and 2 (0 = current-only surface) |
| 10 | Diffeomorphic decoupling |

Super-twisting gains arrive in registers 0x20-0x23; the values actually in use
are readable back at 0x24-0x27.

**Gains are not interchangeable between modes.** With decoupling on, use the
published values divided by the per-channel `2^W_SHIFT` (see `decoupling.v`).
With it off, use the values measured in `tb_stc_current`. The ratio differs per
channel, so there is no single conversion factor.

## Known defects, deliberately left alone

- **The ADC demux guesses the channel.** `acquisition_subsystem.v` ties
  `cmd_valid` high, ignores `cmd_ready` and `w_adc_rsp_channel`, and demuxes on
  a local counter that has no reset. A manual reset restarts the ADC IP while
  the counter keeps its value, which can permanently rotate every channel until
  reconfiguration.
- **Reset release is not synchronised per domain.** `reset_n` is released off a
  50 MHz edge, so the loop domain sees it asynchronously and its async-reset
  registers have a recovery/removal window once per power-up.
- **No bench closes the loop through `iir_filter`.** `tb_stc_current` feeds the
  measurement straight back, so the filter is outside every closed loop under
  test.
