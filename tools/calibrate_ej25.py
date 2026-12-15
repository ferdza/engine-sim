#!/usr/bin/env python3
"""Grid-fit the 1-D exhaust free parameters of the default engine to the published EJ253 anchors.

Anchors (calibration/SOURCES.md, crank figures, loose: production SOHC heads, not this script's cams):
  peak torque 225-230 N*m near 4000-4400 rpm, ~123-130 kW at 5600 rpm.
Free parameters: tailpipe length (m, ES_TAILPIPE) and Darcy friction (ES_PRIMARY_F / ES_TAIL_F).
Run from build-win. Prints one line per (length, friction) and the best by squared relative error.
"""
import itertools, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

RPMS = "4200,5600"
ANCH = {4200: 227.0, 5600: 126.0}   # N*m at 4200, kW at 5600 (mid-range of the published numbers)

def run(L, f):
    env = dict(os.environ, ES_PRIMARY="1", ES_TAILPIPE=str(L), ES_PRIMARY_F=str(f), ES_TAIL_F=str(f), WINEDEBUG="-all")
    out = subprocess.run(["wine", "./engine-sim-headless.exe", "../assets/main.mr", "1.5", RPMS, "1"], env=env,
                         capture_output=True, text=True, timeout=600).stdout
    rows = {int(r.split(",")[0]): r.split(",") for r in out.splitlines() if r[:1].isdigit()}
    t = float(rows[4200][1]); p = float(rows[5600][2])
    err = ((t - ANCH[4200]) / ANCH[4200]) ** 2 + ((p - ANCH[5600]) / ANCH[5600]) ** 2
    return L, f, t, p, err

grid = list(itertools.product([0.6, 1.0, 1.5, 2.0, 2.5], [0.01, 0.02, 0.03]))
with ThreadPoolExecutor(max_workers=3) as ex:
    res = list(ex.map(lambda a: run(*a), grid))
for L, f, t, p, e in sorted(res, key=lambda r: r[4]):
    print(f"L={L:.1f} f={f:.2f}  torque@4200={t:6.1f} N*m  power@5600={p:6.1f} kW  err={e:.4f}")
