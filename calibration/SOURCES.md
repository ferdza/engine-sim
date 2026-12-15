# Calibration sources (provenance)

Only facts and short quotes of figures are kept here, no copied tables or curves.

## EJ25 naturally aspirated (assets/engines/atg-video-2/01_subaru_ej25_eh.mr: bore 99.5 mm, stroke 79 mm, chamber 67 cc -> CR ~10.2, redline 6500)
| Figure | Value | Source | Caveat |
|---|---|---|---|
| EJ253 early US rating | 162 hp @ 5600, 167 lb-ft @ 4400 | https://thinktuning.com/subaru-ej25-engine/ | crank, SOHC |
| EJ253 after 2006 | 175 hp @ 5600, 169 lb-ft @ 4400 | same | crank, SOHC |
| EJ253 metric | 123 kW @ 5600, 229 N*m @ 4000 (Liberty/Exiga, AU) | https://www.australiancar.reviews/?p=52486 | market-specific |
| EJ253 metric range | 225-230 N*m | https://mymotorlist.com/engines/subaru/ej25/ | table, unspecified standard |

No published full torque curve found: these are peak anchors only (peak torque ~225-230 N*m near 4000-4400 rpm,
~123-130 kW near 5600). The script's cam durations/header are not the SOHC production ones, so this is a loose check.

## Simulator vs anchors (full throttle, calibration/*.txt)
- original lumped exhaust: 229 N*m @ 4500, 121 kW @ 5500 (within ~1% of the anchor)
- ES_PRIMARY=1: 207 N*m @ 3000, falls to 161 N*m @ 6000 (not validated, likely too much loss at high rpm)

## Not found / not used
- No vehicle stationary-noise database for cars (UN R51 text only; U.1/U.2 fields are mostly motorcycles).
- OpenWAM (GPLv3) used as a methods reference only; no code copied.

## Unequal-length headers (OEM EJ rumble)
- Mechanism (unequal runners make pulses reach the collector off-beat; firing order unchanged):
  https://www.slashgear.com/1970710/subaru-unequal-length-headers-rumble-sound ,
  https://www.jalopnik.com/1933843/subaru-unequal-header-length-exhaust-sound/ ,
  https://www.carthrottle.com/posts/subaru-boxer-rumble-exhaust-explained
- Exact per-cylinder primary lengths were NOT found. One aftermarket design (GrimmSpeed) uses banks of equal runners with one
  set 1.5x the other; a forum guess pairs cylinders 1-3 / 2-4 at different lengths. The script 02_subaru_ej25_uh.mr (2", 3",
  500 mm, 550 mm primaries + 24" collector tube) is the project's own choice and is unverified against a real header.
- Simulated effect (tools/order_analysis.py): half orders 1.5/2.5/3.5 rise ~10-15 dB versus the equal-length script.

## 1-D exhaust robustness across the stock engines (3000 rpm, full throttle, N*m; lumped -> ES_PRIMARY=1 ES_TAILPIPE=1.5)
2JZ 334 -> 338, GM LS V8 711 -> 723, Ferrari F136 V8 472 -> 428, Merlin V12 1848 -> 1906, odd-fire V6 285 -> 299, LFA V10 433 -> 301.
Not validated against real engines; the LFA drop (-30%) and the cost (V10 ~160 us/step vs 57) need work.

## EJ25 tail-pipe calibration grid (tools/calibrate_ej25.py, 1-D exhaust, result in fit_ej25.txt)

Best point: tail 1.5 m, friction 0.01 -> 219.6 N*m @4200, 107 kW @5600 against anchors ~227 N*m and ~126 kW.
Torque is within 3 %, power is ~15 % short at every grid point (102-107 kW), so the shortfall is not a tail-pipe
length/friction effect: it comes from elsewhere in the model (cams, heat loss, friction). The best friction sits at
the lower edge of the grid, so the optimum is not bracketed. Anchors are SOHC production figures, the script is an
approximation: do not read this as a validated calibration. The 1-D exhaust stays OFF by default.
