# STC ripple audit and PWM candidate fix — 2026-09-14

## Result and limits

There is a reproducible PWM defect: changing duty during a carrier period can
commute the complementary outputs immediately, without the programmed dead time.
This is fixed in the working tree. It is a **candidate fix for the excess bench
ripple**, not a hardware-confirmed diagnosis. No FPGA was programmed during this
audit. The user reports that even the preceding reset-only fix (`989a60f`) has not
yet been tested on the board.

The candidate also synchronizes the telemetry packet-start crossing. A timing
failure and a skewed-data regression exposed this second fragile boundary while
validating the PWM change. It can affect interpretation of GUI-only evidence.

The user confirmed alpha = 100, adaptive gains off, feedforward off, decoupling
off, and current-only surfaces. All existing ripple evidence is GUI telemetry;
there was no oscilloscope measurement. Raw capture CSVs are unavailable.

## Corrections to the earlier handoff

The relevant handoff is `handoff/README.md` in boost-fw. The hess-gui README is
the default GitLab template.

### Inductance is not established by the capture fit

The converter thesis supplied by the user is *Desarrollo y control de una etapa
de potencia para una pila de combustible tipo PEM*, Caravelli and Irusta, local
file `G:/My Drive/Posgrado/Bibliografía/Tesinas/Diseño y control de una etapa de potencia.pdf`.
Printed p. 95 (PDF page 97) selects **200 uH** for construction. Printed p. 176
also lists 200 uH as the implemented inductance. This is a design value, not an
independent measurement of the particular SC inductor currently on the bench.

The earlier ~840 uH estimate is not reliable enough to replace that value.
`analyse_capture_4sig.py` differentiates unfiltered raw current with a central
difference at 5814 Hz and regresses against instantaneous commanded duty.
Switching ripple is aliased, the numerical derivative attenuates even in-band
components, and commanded duty is not the realized average bridge voltage over
the telemetry interval. The fitted number is consequently biased.

Also, the handoff's band values are norms of a Hann-windowed amplitude spectrum,
not band RMS values: that normalization gives approximately sqrt(3) times the
signal standard deviation when summed over all non-DC bins. Relative comparisons
with the same settings can still be useful, but the quoted 0.454 A band value
should not be compared directly with the 0.267 A time-domain standard deviation.

A concrete counterexample from `scripts/model_stc_sampled.py`: simulate a known
200 uH plant at 12.19 V / 18.28 V, lambda = 0.1 and alpha = 100, log every 43
control ticks, and apply that same regression. It reports **1116 uH with 0.792
correlation**. A correlation around 0.8 does not establish physical inductance.

At the ideal equilibrium duty 1 - 12.19/18.28 = 0.333, 200 uH and 20.006 kHz,
the expected triangular switching ripple is about **1.01 A peak-to-peak, 0.293 A
standard deviation**. This is comparable to the regular ~0.9 A peak-to-peak
ripple in capture A. It does not explain the isolated negative spikes, all of
the reported spectral peaks, or the user's PI/STC difference. Those remain
experimental questions. In particular, the reported ~1 kHz content is not
automatically explained by the fundamental PWM alias.

### Commanded-duty oscillation does not prove the original diagnosis

Noise or aliased switching ripple entering feedback also makes the controller
modulate its duty. Oscillation in `d_1` proves that duty is varying; it does not
by itself distinguish physical low-frequency current oscillation, feedback
measurement contamination, and high-frequency content aliased by telemetry.

### The ideal PWM model did not exonerate the hardware PWM

An ideal-switch plant cannot reproduce bridge conduction during missing dead
time, unequal gate-driver delays, analog switching transients, or combinational
glitches. Testing duty latching in that model does not rule out these effects.
The earlier latch simulation also assigns the new duty to the entire control
interval containing a wrap, including the portion before the wrap.

The earlier models clamp current at zero even though the plant is synchronous,
and evaluate the updated filter/integrator before computing duty. RTL registers
instead observe the previous state on the same edge. The new diagnostic model
allows signed current and follows that ordering. Its averaged variant agrees
with the actual RTL testbench to the displayed precision:

| L | Mean current | Standard deviation | Peak-to-peak |
|---|---:|---:|---:|
| 200 uH | 0.50026 A | 0.05187 A | 0.15527 A |
| 840 uH | 0.49983 A | 0.02110 A | 0.06048 A |

These are **averaged ideal-plant simulations**, without switching ripple, gate
driver behavior, or ADC channel errors. They are not measurements.

## Reproduced defect and implementation

Previously, `pwm_generator` compared its live counter against the live duty word
and drove the output pins combinationally. Example: with counter approximately
904 and duty 2048, low is on. Change duty to 512: low turns off and high turns on
in the same simulation instant. The comparator's one-count dead band was skipped.
Duty changes every 4 us, approximately 12.5 times per carrier period. Carry
glitches in the counter/duty comparators were also able to reach the pins.

`tb_pwm_updates` fails on the original RTL with:

```
FATAL: live duty changed gate outputs between PWM clock edges
```

The revised path is:

1. Registered control duty remains in the 250 kHz domain.
2. A source-clock toggle crosses two synchronizer stages. Both duty words are
   captured together in the 81.94 MHz domain after they have settled. The source
   holds them for 4 us; destination capture takes under 37 ns nominally. SDC
   limits the data path to 12 ns. This interface relies on these clock rates and
   the registered source; it is not an arbitrary-rate asynchronous FIFO.
3. Each PWM latches its latest received duty once per 4096-count period.
4. Both gate outputs are registered. A complete PWM clock separates opposite
   gate activations; zero and full-scale duty do not wrap the comparison.
5. Disable asserts asynchronously; enable is synchronized in the PWM domain.
   System reset disables both stages as well, with local synchronized release.

The PWM frequency and nominal one-tick dead time are retained (about 20.006 kHz
and 12.2 ns). **This establishes a digital non-overlap interval; it does not
establish whether 12.2 ns is sufficient for the external power switches.** That
requires gate-driver/device timing or a gate measurement.

Duty latching adds a carrier-boundary wait of up to about 50 us, plus the short
clock-domain transfer. It affects PI as well as STC; settling and ripple need
verification on both. The ideal model does **not** predict a general ripple
reduction from latching alone. Gains, surfaces, filter coefficients, and the
STC algorithm have not been changed.

The PWM-enable reset in `922c5e3` should stay: it prevents integration against a
disabled converter. That commit also changed the bitstream after the integrator
repair, so the before/after observation does not isolate reset gating as the
cause of the steady-state ripple.

## Verification

### Final build and bitstreams

Quartus 25.1 full compilation completed **2026-09-14 19:05:06 local time**:
0 errors, 0 critical warnings, 126 other warnings. Across timing corners,
worst setup slack is **+1.648 ns**, hold **+0.148 ns**, recovery **+7.916 ns**,
removal **+0.416 ns**. No unconstrained clocks or input/output paths.
Resource use: 35,130 / 49,760 logic elements (71%), 2,623 registers.

Local artifacts (not programmed into hardware):

| Image | Location | SHA-256 |
|---|---|---|
| Final candidate | `boost.sof`, also `handoff/bitstreams/boost-stc-pwm-candidate.sof` | `b3b63859b336d09861a62ccc795403dbafc4eeadce8de5b10e0467abf3fc756c` |
| Reset-only baseline, exact `989a60f` image | `handoff/bitstreams/boost-989a60f-reset-only.sof` | `830b4b4c86c93b9d073de83a557ec66550fb8df292dd5651ca9581425488a470` |

The final build log is `handoff/logs/pwm-fix-build.log`. Intermediate builds
exposed reset recovery and telemetry hold failures; the hashes above refer only
to the final timing-passing candidate and the saved original baseline.

### Telemetry transfer correction

`klv_packer` publishes a packet and `init_tx` at 250 kHz; `klv_tx` previously used
that start directly at 50 MHz. One candidate placement reported a -3.440 ns hold
path from packer packet bit 21 to the transmitter's packet register. A new
regression drives start just before a destination edge and lets packet data
arrive 5 ns later. The original boundary captures stale data; the corrected
boundary passes. This stimulus models routing skew; it is not a measurement of
the historical bitstreams and does not prove they corrupted the captured data.

The start now crosses two destination FFs before capture. The packet remains
held by the source during that interval; SDC constrains its settling to 20 ns,
with an exception only for the inapplicable publication-edge hold check. The
start's first synchronizer stage is the only cut control endpoint. Packet
formats, selection masks, and calibration remain unchanged.

The candidate includes **both PWM and telemetry corrections**. An improvement
in its GUI trace alone would not identify which correction caused it; a gate
and current scope trace would help distinguish them.

### Regression results

- Original PWM regression: 7/7 pass.
- New PWM regression: original design fails; fixed design passes asynchronous
  duty-change, full-tick non-overlap, immediate disable, and exact pulse counts
  for D = 0, 1, 2048, 4094, 4095.
- New PWM subsystem regression: 300 coherent two-channel transfers across
  changing clock phases, independent disable, and system reset/restart pass.
- Telemetry CDC regression: original boundary fails on skewed packet data;
  synchronized start passes. Existing communication subsystem tests: 38/38 pass.
- New STC/filter RTL regression: actual `iir_filter`, `s_current`, `stc`, duty
  conversion and output register, signed averaged plant, ADC quantization,
  assertions for mean error and excessive ripple.

New tests are included in the corresponding Questa phase scripts. The checked-in
focused runner compiles the PWM and STC/filter tests without the ADC vendor IP:

```
wsl -- bash scripts/run_pwm_regressions.sh
python scripts/model_stc_sampled.py
```

The ADC command/response demultiplexer and global reset-release synchronization
remain separate open issues. They were not changed in this candidate, so a bench
comparison leaves the controller gains, surfaces and measurement filter fixed.

## Bench comparison that can decide the ripple question

1. Establish the reset-only baseline with the saved
   `handoff/bitstreams/boost-989a60f-reset-only.sof`. Read back lambda and alpha
   before LOAD: nominally 0.1 (410/4096) and 100. Confirm the mode bits.
2. At fixed supplies and 0.5 A reference, capture **s_1, i_sc, d_1 together**,
   first with PI current control and then STC (lambda 0.1, alpha 100). Keep
   voltage loops, feedforward, adaptive gains and decoupling off for this
   comparison. Keep capture selection/duration identical and save CSV plus
   metadata. No reference ramp during the capture.
3. With a current-only surface, `s_1 = filtered_i_sc - i_sc_ref`, even while PI
   is selected, since the surface is combinational. Thus `s_1 + 0.5 A` provides
   the actual filtered current seen by feedback. Compare its ripple separately
   from raw `i_sc`. A post-processing filter on undersampled raw data cannot
   recover this information after aliasing.
4. Repeat the same PI/STC comparison with the final candidate. `d_1` remains the
   commanded duty; it is not a new telemetry channel for the period-latched duty.
5. If available, scope both gate signals around duty transitions and the current
   over several 50 us periods. This distinguishes physical ripple and switching
   transients from telemetry artifacts. Record the gate dead time as well.

Do not choose new STC gains from the discarded 840 uH fit. If filtered `s_1`
still has a large oscillation after the PWM correction, use that evidence for
the next control/filter/sampling change rather than assuming this candidate
has resolved the bench symptom.
