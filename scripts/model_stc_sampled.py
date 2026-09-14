"""Diagnostic switched plant with actual RTL delays and signed current.

Run with Python + numpy. This is an ideal electrical model, not bench evidence.
The controller arithmetic follows stc.v; RTL comparison is tb_stc_filtered.v.
"""
import math
import numpy as np

TS = 4e-6
PWM_CLOCK = 50e6 * 59 / 36
PERIOD = 4096 / PWM_CLOCK
B0 = 0x0269A989


def run(lam=0.1, alpha=100, inductance=200e-6, seconds=0.15,
        sample_period=4e-6, sample_phase=0, latch=False, cutoff=None,
        averaged=False):
    # Event-driven simulation: sample, loop and carrier boundary times.
    i, y, z, duty, pending = 0.0, 0, 0, 0, 0
    raw = 0
    lam, alpha = round(lam*4096), round(alpha*4096)
    beta = B0 if cutoff is None else round(2*math.pi*cutoff*TS*2**30)
    next_adc, next_loop = sample_phase, TS
    t = 0.0
    count = 0
    log = []
    eps = 1e-12
    while t < seconds:
        # Exact integration between PWM edges or digital updates.
        base = math.floor((t+eps)/PERIOD)*PERIOD
        edges = (base+1/PWM_CLOCK, base+(duty+1)/PWM_CLOCK, base+PERIOD)
        nxt = min(next_loop, next_adc, *(e for e in edges if e > t+eps))
        phase = ((t+nxt)/2) % PERIOD
        on = 1/PWM_CLOCK <= phase < (duty+1)/PWM_CLOCK
        drive = duty/4096 if averaged else float(on)
        i += (12.19 - (1-drive)*18.28)*(nxt-t)/inductance
        t = nxt
        if abs(t-next_adc)<eps:
            adc = min(4095, max(0, round((19994879-i*2**20)/9456)))
            raw = 19994879 - 9456*adc
            next_adc += sample_period
        if abs(t-next_loop)<eps:
            # All loop registers see old filter/integrator values (Verilog NBA).
            s = y - 524288
            sign = (s>0)-(s<0)
            prop = ((lam*math.isqrt(abs(s)<<20))>>12)*sign
            step = (sign*alpha*1125899907)>>28
            u = min(1048575, max(-1048576, -(prop+(z>>12))))
            pending = min(3686, max(0, (u*4095)>>20))
            if not latch:
                duty = pending
            z = min(2**33, max(-2**33, z+step))
            y = (beta*raw + (2**30-beta)*y)>>30
            count += 1
            if t>seconds/2:
                log.append((i, raw/2**20, y/2**20, duty/4096))
            next_loop += TS
        if latch and abs(t-(base+PERIOD))<eps:
            duty = pending
    values = np.array(log)
    return values


def describe(values):
    cur=values[:,0]
    sp=np.abs(np.fft.rfft((cur-cur.mean())*np.hanning(len(cur))))
    freq=np.fft.rfftfreq(len(cur), TS)[np.argmax(sp[1:])+1]
    return f'mean={cur.mean():.4f} std={cur.std():.4f} pp={np.ptp(cur):.4f} f={freq:.0f} duty_std={values[:,3].std():.4f}'


if __name__ == '__main__':
    for ind in (200e-6, 470e-6, 840e-6):
        for lam in (.1,.05,.01):
            print(f'L={ind*1e6:.0f} lambda={lam} '+describe(run(lam=lam,inductance=ind)),flush=True)
    # Reproduce the handoff's biased inductance fit on a known 200 uH plant.
    trace = run(inductance=200e-6, seconds=.5)
    current, duty = trace[::43,1], trace[::43,3]
    drive = 12.19-(1-duty)*18.28
    didt = np.gradient(current)*250000/43
    estimate = np.dot(drive,drive)/np.dot(drive,didt)
    print(f'Alias counterexample: true L=200 uH, fitted L={estimate*1e6:.0f} uH, '
          f'correlation={np.corrcoef(drive,didt)[0,1]:.3f}')
