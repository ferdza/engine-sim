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
