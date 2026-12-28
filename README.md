# hess-regulation

FPGA firmware for a dual-boost hybrid energy storage system (HESS): a battery
converter and a supercapacitor converter sharing a common DC bus on a Terasic
DE10-Lite (`MAX 10 10M50DAF484C7G`). The companion host application lives in
[hess-gui](https://github.com/bengubkien/hess-gui).

Each converter supports two runtime-selectable control laws — a cascaded PI
controller and a super-twisting sliding-mode controller (STC) — configured over
UART, alongside real-time KLV telemetry and on-board seven-segment readout.

| Parameter | Value |
|---|---|
| Target FPGA | Intel MAX 10 `10M50DAF484C7G` (Terasic DE10-Lite) |
| Control loop | `250 kHz` (`4 us` period), `sfix32_En20` signals (`sfix32_En12` STC gains) |
| PWM stages | 2× complementary 12-bit (`~20 kHz` at `81.94 MHz`, 1-tick dead time) |
| Host link | UART `921,600` baud (`8N1`), CRC-16/MODBUS commands + KLV telemetry (Protocol **3**) |
| Toolchain | Quartus Prime Lite (synthesis) · Questa FPGA Edition (simulation) · Doxygen (docs) |

## Architecture

![Top-level RTL view of boost.v](assets/rtl_top.svg)

*Top-level Quartus RTL Viewer hierarchy of `src/top/boost.v` (click to zoom).*

### Clock domains

| Clock | Frequency | Source | Consumers |
|---|---|---|---|
| `MAX10_CLK1_50` | `50 MHz` | On-board crystal | `reset_controller`, `uart_rx` / `uart_tx`, `uart_rx_decoder` RX & register FSM, `klv_tx` |
| `loop_clk` | `250 kHz` | `ip/clk_generator` PLL | `processing_subsystem`, `control_subsystem`, `telemetry_sequencer`, `klv_packer`, `display_subsystem` |
| `pwm_clk` | `81.94 MHz` | `ip/clk_generator` PLL | `pwm_subsystem` (12-bit counters and complementary gate outputs) |
| `sampling_clk` / ADC PLL | `25 MHz` / `10 MHz` | `ip/adc` internal PLL | `acquisition_subsystem` (Qsys Modular ADC sequencer) |

## Hardware & board controls

Converter numbers follow the hardware tags: **1 = battery**, **2 = supercapacitor**.

### Converters & I/O pins

| Converter | Enable | Active LED | Gate pins (low / high) | Telemetry tags |
|---|---|---|---|---|
| **1 — Battery** | `SW[0]` | `LEDR[6]` | `ARDUINO_IO[10]` / `ARDUINO_IO[11]` | `d_1`, `s_1`, `lambda_1`, `alpha_1` |
| **2 — Supercapacitor** | `SW[1]` | `LEDR[7]` | `ARDUINO_IO[12]` / `ARDUINO_IO[13]` | `d_2`, `s_2`, `lambda_2`, `alpha_2` |

- **UART:** `ARDUINO_IO[0]` = RX, `ARDUINO_IO[1]` = TX.
- **Manual reset:** `KEY[1]` (active low, falling-edge triggered via `reset_controller`).
- **ADC channels:** `1 = i_sc`, `2 = v_bus`, `3 = i_bat`, `4 = v_sc`, `5 = v_bat` (fixed hardware indices, independent of converter numbers).

### Seven-segment display (`HEX0..HEX5`)

| Switch | `0` | `1` |
|---|---|---|
| `SW[9]` | Converter 1 group (`i_bat` / outer-loop `v_sc`) | Converter 2 group (`i_sc` / outer-loop `v_bus`) |
| `SW[8]` | Current (`A`) | Voltage (`U`) |
| `SW[7]` | Measured value | Active reference |

## Control & UART configuration

The host configures the controller via register `0x00` (`control_config`) over
UART; physical switches only gate the PWM outputs and select the display.

### `control_config` bit map (`0x00`)

| Bit(s) | Function |
|---|---|
| `0` | Control law: `0` = cascaded PI, `1` = super-twisting (STC) |
| `1`, `2` | PI cascade enable: SC (`2`) and battery (`1`); `0` uses host current reference directly |
| `3` | Voltage feedforward enable |
| `4`, `5` | STC adaptive gain law: SC (`2`) and battery (`1`) |
| `6` | Reserved (unused) |
| `7` | Bus-voltage PI gain scheduling enable |
| `8`, `9` | STC cross-coupled sliding surface: SC (`2`) and battery (`1`); `0` = current-only surface |
| `10` | Diffeomorphic decoupling enable |

### Key UART registers (Protocol 3)

| Address | Access | Description |
|---|---|---|
| `0x00` | R/W | `control_config` (16-bit mode word) |
| `0x01` | R/W | Telemetry run (`0` = stop, `1` = run) |
| `0x02` | R/W | 13-bit telemetry signal mask (writable while stopped) |
| `0x03`, `0x04` | RO | Active sample divider, saturating dropped-row counter |
| `0x10`–`0x13` | R/W | References: `i_sc_ref`, `i_bat_ref`, `v_sc_ref`, `v_bus_ref` (`sfix32_En20`) |
| `0x20`–`0x23` | R/W | Fixed STC gains: `lambda_sc`, `alpha_sc`, `lambda_bat`, `alpha_bat` (`sfix32_En12`) |
| `0x24`–`0x27` | RO | Live STC gains in use (tracks adaptive law when enabled) |
| `0x70`, `0x71` | RO | Board status (`[1:0]` = `SW[1:0]`), protocol version (`3`) |

> **Operational notes**
> - **Startup order:** When closing cross-coupled loops, enable converter 2 (SC / bus) before converter 1 (battery / SC voltage).
> - **Mode-specific STC gains:** Gains are not interchangeable between decoupled and undecoupled modes. With decoupling on, divide the published model gains by each channel's `2^W_SHIFT` (see `src/rtl/control/stc/decoupling.v`); with it off, use the bench gains validated in `tb_stc_current`.
> - **Protocol compatibility:** Register `0x71` reports **3** (`1 = battery`, `2 = SC`). Legacy Protocol 2 used swapped converter numbers (`1 = SC`, `2 = battery`); keep firmware and `hess-gui` versions matched.

## Repository layout

| Path | Contents |
|---|---|
| `src/top/boost.v` | Top-level ports, clocking, reset, and subsystem wiring |
| `src/rtl/acquisition/` | Modular ADC command sequencer and response demultiplexer |
| `src/rtl/processing/` | Affine ADC calibration (`sfix32_En20`) and first-order IIR filters |
| `src/rtl/control/` | Cascaded PI, gain scheduling, STC, adaptive law, feedforward, decoupling |
| `src/rtl/communication/` | UART RX/TX, CRC-16/MODBUS register bank, KLV telemetry pipeline |
| `src/rtl/peripherals/` | Complementary PWM drivers and seven-segment display pipeline |
| `src/rtl/utils/` | Power-on/manual reset controller, divider, square root |
| `tb/phase_1..3/` | Unit, closed-loop plant, and subsystem testbenches |
| `ip/` | Qsys Modular ADC system and clock PLL |
| `constraints/boost.sdc` | TimeQuest timing constraints |
| `Doxyfile`, `scripts/` | Doxygen configuration and Verilog documentation filter |
| `assets/` | Documentation figures (`rtl_top.svg`) |

## Build, simulate & docs

**Synthesize (Quartus):** open `boost.qpf` in Quartus Prime or run:

```bash
quartus_sh --flow compile boost
```

`.sof` SRAM images are git-ignored (rebuild rather than trusting stale local
files); `boost.pof` is tracked as the internal-flash release image flashed by
the bench GUI.

**Simulate (Questa):** from the repository root:

```bash
vsim -c -do tb/run_all.do
```

Run individual tiers with `tb/phase_1/run_phase_1.do` (leaf modules),
`tb/phase_2/run_phase_2.do` (controllers against plant models), or
`tb/phase_3/run_phase_3.do` (subsystem integration).

**Documentation (Doxygen):** RTL headers use `/** ... */` Doxygen markup; build
the HTML reference into `docs/html/index.html` (git-ignored) with:

```bash
doxygen Doxyfile
```

## Known defects

- **ADC demux channel tracking:** `acquisition_subsystem.v` ties `cmd_valid`
  high, ignores `cmd_ready` and `w_adc_rsp_channel`, and demultiplexes using an
  unreset local counter. A manual reset restarts the ADC IP while leaving the
  counter intact, which can permanently rotate channels until FPGA
  reconfiguration.
- **Per-domain reset release:** `reset_n` releases on a `50 MHz` edge.
  `pwm_subsystem` synchronizes release locally, whereas the `250 kHz` loop
  domain sees `reset_n` directly and has a recovery/removal window once per
  power-up or manual reset.

## Credits and License

Developed for the hybrid energy storage system test bench at GECEP, UNLP.
Released under the MIT License (see `LICENSE`).
