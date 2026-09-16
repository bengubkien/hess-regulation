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

A subset also runs under Icarus Verilog, which is faster for quick checks:

```bash
bash scripts/run_pwm_regressions.sh
```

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

## Ripple investigation: where it stands

Measured on the bench with a controlled gain sweep (2026-09-15), four gain
settings inside one 30 s capture:

- **The ripple is made by the controller, not by switching.** Changing alpha
  from 100 to 1 dropped filtered ripple 3.9x, seconds apart on the same
  bitstream. Switching ripple cannot respond to a gain change.
- **Alpha dominates and the ripple is linear in it:**
  `filtered std ~ 0.0018 * alpha + 4.6 * lambda^1.5` amps. Alpha = 100 was
  enormously oversized. Power-up defaults are now alpha = 2, lambda = 0.01.
- **The ~1 kHz content is a real limit cycle**, not telemetry aliasing: the
  measured gain and phase between raw and filtered current match `iir_filter`
  alone, and the peak moves with the gains.
- **The inductance is ~200 uH**, the thesis design value. Closed-loop
  cross-spectra give 150-460 uH, and correcting for front-end attenuation pulls
  that to roughly 95-290 uH. An earlier 840 uH estimate was an artefact of the
  fitting method and should not be used.
- **Models need a ~600-800 Hz lag upstream of the ADC** to match the capture.
  That cutoff is fitted, not measured — it stands in for an unidentified lag in
  the analog current-sense path.

Open, in the order worth doing:

1. **About 0.1 % of telemetry packets are corrupt** — isolated samples, the two
   KLV chunks corrupting independently, which points at a packet boundary. This
   capture postdates the `klv_tx` CDC fix in `804ca88`, so either the fix is
   incomplete or the board was running something else. Everything downstream is
   telemetry evidence, so resolve this first.
2. **Get a scope on the inductor current.** There is still no oscilloscope
   measurement anywhere in this work.
3. **Check the current-sense path for the ~700 Hz lag.** If it is an
   anti-aliasing filter that can be widened, that buys more bandwidth than any
   gain change.
4. **Record the measured plant.** Comments still refer to 24 V to 48 V; the
   bench runs 12.19 to 18.28 V.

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
  measurement straight back, so its sweep says nothing about the limit cycle.
