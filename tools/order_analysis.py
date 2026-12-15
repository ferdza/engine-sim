#!/usr/bin/env python3
"""Order tracking of an engine recording: level of each engine order versus rpm.

usage: order_analysis.py audio.wav rpm.csv [--png out.png] [--cyl 4]
  rpm.csv has columns t,rpm (the headless runner writes it next to its WAV). For a real recording give any
  rpm estimate with the same columns. Levels are dB re the loudest order, so recordings with an unknown gain
  and the simulator (which levels its output) compare on SHAPE only, never on absolute dB(A).
"""
import argparse, csv
import numpy as np
from scipy.io import wavfile
from scipy.signal import stft

ap = argparse.ArgumentParser()
ap.add_argument("wav"); ap.add_argument("rpm"); ap.add_argument("--png"); ap.add_argument("--cyl", type=int, default=4)
a = ap.parse_args()

fs, x = wavfile.read(a.wav)
x = x.astype(float) / (np.iinfo(x.dtype).max if x.dtype.kind == "i" else 1.0)
if x.ndim > 1: x = x.mean(axis=1)
rows = list(csv.DictReader(open(a.rpm)))
t_rpm = np.array([float(r["t"]) for r in rows]); rpm = np.array([float(r["rpm"]) for r in rows])

nper = 8192                                   # 0.19 s at 44.1 kHz: resolves ~5 Hz
f, t, Z = stft(x, fs, nperseg=nper, noverlap=nper * 3 // 4)
P = np.abs(Z) ** 2
orders = np.arange(0.5, 4 * a.cyl / 2 + 0.01, 0.5)   # up to 2x the firing order
tab = []
for k, tk in enumerate(t):
    r = np.interp(tk, t_rpm, rpm)
    if r < 500: continue
    base = r / 60.0
    lev = []
    for o in orders:
        fo = o * base
        if fo > fs / 2 - 50: lev.append(np.nan); continue
        band = (f > fo - 0.04 * fo - 3) & (f < fo + 0.04 * fo + 3)
        lev.append(P[band, k].sum())
    tab.append((r, lev))
tab.sort()
R = np.array([r for r, _ in tab]); L = 10 * np.log10(np.array([l for _, l in tab]) + 1e-20)
L -= np.nanmax(L)
fire = a.cyl / 2
print("rpm  | " + " ".join(f"{o:4.1f}" for o in orders))
for lo in range(1000, int(R.max()) + 500, 1000):
    m = (R >= lo) & (R < lo + 1000)
    if m.any(): print(f"{lo:4d} | " + " ".join(f"{v:4.0f}" for v in np.nanmean(L[m], axis=0)))
print(f"(firing order = {fire:g}; dB re loudest order; columns are engine orders)")
if a.png:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    plt.figure(figsize=(9, 5))
    for i, o in enumerate(orders):
        if o in (fire, fire * 2, 1.0, 0.5, 2.0): plt.plot(R, L[:, i], ".", ms=3, label=f"order {o:g}")
    plt.xlabel("rpm"); plt.ylabel("dB re loudest order"); plt.legend(); plt.grid(alpha=.3); plt.savefig(a.png, dpi=110)
