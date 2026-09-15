# STC ripple: the gain sweep of 2026-09-15

**Supersedes the amplitude reasoning in** `handoff/README.md` sections 4-6 **and
in** `docs/stc-ripple-audit-2026-09-14.md`. The fixes and defects those
documents describe still stand; what changes is the evidence about where the
ripple comes from and how big it actually is.

**Capture:** `handoff/measurements/raw/2026-09-15-gain-sweep.csv` (plus
`.meta.json`), 30 s, 2906.98 Hz, 81 280 rows, channels `i_sc` (raw ADC), `s_1`,
`alpha_1`, `lambda_1`, `d_1`. Current-only surface, so `s_1 + 0.5 A` is the
filtered current the loop actually sees.

The raw file is committed this time. The three 2026-09-14 captures were deleted
before they could be re-analysed and survive only as a transcript.

---

## 1. What is new: the comparison is controlled

The gains were changed live during the capture, giving four settings inside one
30 s window - same bitstream, same operating point, same PWM, seconds apart.
The 2026-09-14 lambda comparison was two captures 30 s apart and was never
back-to-back; this one is.

| seg | t [s] | alpha | lambda | i_sc raw std | filtered std | d_1 std | mean i_sc | mean s_1 | peak |
|---|---|---|---|---|---|---|---|---|---|
| A | 0.00-7.76 | 100.1 | 0.0500 | 0.2874 | 0.2226 | 0.0250 | 0.5010 | +0.0015 | 1208 Hz |
| B | 7.76-14.85 | 1.0 | 0.0500 | 0.0930 | 0.0572 | 0.0113 | 0.4999 | +0.0002 | 1348 Hz |
| C | 14.85-21.81 | 1.0 | 0.0200 | 0.0385 | 0.0112 | 0.0021 | 0.5001 | +0.00003 | 1264 Hz |
| D | 21.82-30.00 | 20.0 | 0.0100 | 0.0836 | 0.0670 | 0.0043 | 0.5003 | +0.0004 | 1081 Hz |

**A to B changes only alpha** (100 to 1): filtered ripple falls **3.9x**.
**B to C changes only lambda** (0.05 to 0.02): it falls a further **5.1x**.

Reproduce with `python handoff/analysis/analyse_gain_sweep.py <csv>`.

## 2. The ripple is made by the controller. This is now settled.

Switching ripple cannot respond to a gain change. The same board, the same
20.006 kHz carrier and the same 12.19 to 18.28 V operating point produce
0.2226 A of filtered ripple at alpha = 100 and 0.0112 A at alpha = 1, seven
seconds apart.

This **kills the counter-hypothesis** raised in
`stc-ripple-audit-2026-09-14.md` - that the ~0.9 A peak-to-peak of capture A was
simply the ~1.01 A triangular switching ripple of a 200 uH inductor. In segment
C the *entire* raw current spans 0.198 A peak to peak. The original handoff's
diagnosis was right; it just never had a controlled experiment to prove it.

## 3. Alpha is the dominant term, and the ripple is linear in it

Fitting the four points to `ripple = a * alpha^p + b * lambda^q` picks `p = 1`
decisively (every other exponent family more than doubles the error):

```
filtered-current std  ~  0.0018 * alpha  +  4.6 * lambda^1.5      [A]
```

| seg | alpha share of the predicted ripple |
|---|---|
| A (alpha = 100) | **77 %** |
| D (alpha = 20) | **88 %** |
| B (alpha = 1) | 3 % |
| C (alpha = 1) | 12 % |

Two parameters on four points: `p = 1` is well determined, `q = 1.5` is not -
there are only three distinct lambda values, and 1.5 and 2.0 fit nearly as well.

**alpha = 100 is enormously oversized for this plant.** The equilibrium duty is
set by `1 - v_sc/v_bus`, and v_sc drifts at roughly 0.005-0.05 V/s as the
supercapacitor discharges - a few times 1e-3 per second in duty. alpha is in
duty per second. alpha = 1 already carries two to three orders of magnitude of
margin over that drift.

And it buys very little. From the validated model, going alpha = 5 to 100
multiplies the ripple by **10x** while improving the 0.5 to 1.0 A step only from
4.7 ms to 0.86 ms:

| alpha | filtered ripple (lambda = 0.02) | step to 0.95 A |
|---|---|---|
| 1 | 0.021 | 16.5 ms |
| 2 | 0.023 | 9.7 ms |
| 5 | 0.025 | 4.7 ms |
| 20 | 0.059 | 1.4 ms |
| 100 | 0.260 | 0.86 ms |

Below alpha ~ 5 the ripple hits a floor set by lambda and the loop lag, so
lowering alpha further only costs response. **alpha ~ 2-5 with lambda ~
0.01-0.02** is the sensible working point.

**Lowering the gains costs no steady-state accuracy.** The mean error the
controller sees is 1.5 mA or less in every segment and is *smallest* at
alpha = 1 (25 uA). The integrator is not what holds the mean; it was already
exact.

## 4. Two things had been corrupting the evidence

### 4.1 About 0.1 % of telemetry packets are garbage

`d_1` reaching 16.0 when it cannot exceed 0.9, lambda reading 168028, alpha
reading -3920. They are **isolated single samples**, one every ~165 ms, and the
two KLV chunks corrupt **independently** (110 in chunk 0, 121 in chunk 1, zero
co-occurrences against 0.2 expected by chance) - the signature of a
packet-boundary problem, not a global one.

They inflate the standard deviation badly, and **worse when the true ripple is
smaller**:

| seg | i_sc std with glitches | cleaned | inflation |
|---|---|---|---|
| A | 0.4484 | 0.2874 | 1.56x |
| B | 0.2645 | 0.0930 | 2.84x |
| C | 0.3462 | 0.0385 | **8.98x** |
| D | 0.3440 | 0.0836 | 4.12x |

Every ripple number quoted in the earlier documents was computed with these in.
The 2026-09-14 result "lambda = 0.1 to 0.05 gives -25 %" was therefore measuring
mostly glitch contamination; the real lambda effect is far larger, as segment
B to C shows.

This capture is dated **after** `804ca88`, the commit whose `klv_tx` CDC fix was
supposed to close exactly this. Either the board was not running that bitstream,
or the fix is incomplete. **This needs resolving before any further telemetry
evidence is trusted.**

### 4.2 The models were missing a lag ahead of the ADC

All four models in `handoff/analysis/` hand the plant current straight to the
ADC, and all four land 3-5x low. Adding a first-order lag of roughly 600-800 Hz
*upstream of the converter* - the analog current-sense path - at the thesis
inductance of **200 uH** reproduces the capture:

| seg | i_adc sim / meas | filtered sim / meas | d_1 sim / meas | f_lc sim |
|---|---|---|---|---|
| A | 0.199 / 0.287 | 0.172 / 0.223 | **0.0253 / 0.0250** | 882 Hz |
| B | 0.036 / 0.093 | 0.027 / 0.057 | 0.0075 / 0.0113 | 1193 Hz |
| C | 0.026 / 0.039 | 0.022 / 0.011 | 0.0027 / 0.0021 | 598 Hz |
| D | **0.084 / 0.084** | 0.078 / 0.067 | 0.0055 / 0.0043 | 598 Hz |

Within about 2x everywhere and near-exact on the two high-alpha segments,
against 3-5x low with the lambda ordering inverted before. See
`handoff/analysis/model_stc_frontend.py`.

The same lag explains a second thing the audit doc found puzzling: why a 200 uH
inductor does not show its ~1 A peak-to-peak switching ripple in `i_sc`. A
700 Hz front end attenuates 20 kHz by roughly 30x.

**The cutoff is fitted, not measured.** It stands in for whatever lag lies
between the inductor and the ADC word. What localises it to *that* side of the
ADC is section 5.

## 5. The lag is upstream of the ADC, and the ~1 kHz oscillation is real

`i_sc` (raw) and `s_1` (filtered) travel in the **same KLV chunk**, so they are
sampled together and the transfer between them is `iir_filter` alone. Measured:

| seg | f | coherence | gain meas / IIR pred | excess phase |
|---|---|---|---|---|
| A | 1000 Hz | 0.87 | 0.856 / 0.832 | -0.6 deg |
| D | 1000 Hz | 0.96 | 0.885 / 0.832 | +1.0 deg |
| D | 800 Hz | 0.93 | 0.985 / 0.882 | -5.8 deg |

Two conclusions:

1. **Nothing between the ADC and the sliding surface adds delay.** The 1.5 kHz
   IIR accounts for all of it. So the missing lag in section 4.2 is analog, or
   in the conversion itself - not in the FPGA datapath.
2. **The ~1 kHz content is genuine, not aliased.** Aliased content cannot
   reproduce the filter's gain *and* phase at its apparent frequency. The peak
   also moves with the gains (1081-1348 Hz measured, 598-1193 Hz in the model)
   the way a limit cycle does. This closes the question left open in
   `handoff/README.md` section 8 item 2 - the one that was said to need a scope.

## 6. The 200 uH design value survives

The plant from duty to current is an integrator, so `|i/d| = v_bus/(L*2*pi*f)`.
Estimated from the closed-loop cross-spectra - **magnitude only, so telemetry
packet skew cannot bias it** - over the coherent 600-1350 Hz band:

| seg | L from H1 | L from H2 |
|---|---|---|
| A | 352 uH | 246 uH |
| B | 461 uH | 346 uH |
| C | 362 uH | 206 uH |
| D | 190 uH | 148 uH |

150-460 uH, and correcting for the section 4.2 front-end attenuation pulls it to
roughly 95-290 uH. Consistent with the thesis's **200 uH**. The 840 uH fit from
2026-09-14 is not supported; `stc-ripple-audit-2026-09-14.md` was right to
reject it, and no gains should be derived from it.

## 7. What to do next

1. **Find out why telemetry packets are still corrupting** (section 4.1), and
   confirm which bitstream the board was running for this capture. Everything
   downstream is telemetry evidence.

   **Read the gains off the board before reprogramming it.** The operator
   reports that after flashing, the super-twisting gains are effectively zero
   until LOAD is pressed - the symptom `989a60f` was meant to fix. Tracing the
   committed RTL does not turn up a hole: `lambda_sc`/`alpha_sc` carry
   power-up initialisers *and* a reset branch, and `adaptive_law` holds
   lambda_0 rather than zero while in reset. Note that the GUI reads
   0x20-0x23, the 50 MHz shadow registers, while the controller uses separate
   loop-domain registers that only take the shadow's value on a LOAD edge - so
   the two can legitimately disagree. The cheap discriminator is to power up,
   touch nothing, and stream telemetry: `alpha_1`/`lambda_1` are
   `alpha_sc_live`/`lambda_sc_live`, the applied values. Both at 100/0.1 means
   the gains arrive and the fault is elsewhere; GUI at 0.1 with telemetry at 0
   means the loop-domain register is not taking the reset value; both at 0
   means the board is not running this bitstream. Reprogramming first destroys
   that evidence.
2. **Set alpha ~ 2-5, lambda ~ 0.01-0.02** and capture again. The model predicts
   ~0.023-0.025 A filtered ripple, roughly 10x better than segment A.

   *Done in the source:* the power-up defaults are now **alpha = 2
   (`32'h00002000`), lambda = 0.01 (`32'h00000029`)**, in
   `uart_rx_decoder.v` and in `RECOMMENDED_GAINS[False]` in hess-gui's
   `commands.py`. Alpha = 2 rather than lower because the integrator climbs to
   the operating duty in `d_eq/alpha` seconds - 180 ms at 2, 700 ms at 0.5 -
   and the ripple has already flattened by then (0.0245 A against 0.0230 A).
   **The bitstream has not been rebuilt**, so `boost.sof` and `boost.pof` no
   longer match the RTL. See the warning under item 1.
3. **Check the current-sense path for the ~700 Hz lag** (section 4.2) -
   schematic, or a scope on the sensor output against the real current. If it is
   an anti-aliasing filter that can be widened, that raises the achievable
   bandwidth far more than any gain change will.
4. Record the measured plant in the repo, as `handoff/README.md` section 8
   item 4 already asks. The comments still point at 24 V to 48 V; the bench is
   12.19 to 18.28 V.

## Sources of doubt

- The scaling law of section 3 is two parameters on four points. `alpha^1` is
  solid; the lambda exponent is not pinned down.
- The 600-800 Hz front end is a fitted stand-in for an unmeasured lag. It is the
  best single explanation for the amplitude gap, the low observed switching
  ripple and the limit-cycle frequency simultaneously, but it has not been
  confirmed against hardware.
- Segments B and C still sit about 2x from the model. The model has no sensor
  noise and no bus ripple, both of which matter most where the loop is quietest.
- Still no oscilloscope measurement anywhere in this work.
