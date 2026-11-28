## Closed-loop final approach (`arm_calib.closed_loop`)

Seeds 20-39; per (seed, σ) 20 targets (held-out look poses x 2), each run under every servo error model; failed calibrations: 0; targets that left the image at the look pose (dropped from every row): 0. Stop tolerance 0.5 mm, up to 3 looks. Final tool-centre point vs. true target, 3D, mm: median / p95 [95 % bootstrap interval of the p95 over seeds] (simulation).

### ±2° zero offsets and ±1 mm link errors, standard calibration, stand-off h = 40 mm

| servo error model | method | σ 0.3° |
|---|---|---|
| independent | open loop, target from 1 reading | 6.99 / 17.19 [13.0–24.1] |
| independent | open loop, target from mean of 16 | 6.89 / 17.08 [13.3–25.4] |
| independent | one-shot re-localisation (PnP) | 7.23 / 17.06 [12.7–20.1] |
| independent | closed loop, 1 look | 3.29 / 5.76 [5.1–6.1] |
| independent | closed loop, 2 looks | 3.20 / 5.77 [5.1–6.1] |
| independent | closed loop, 3 looks | 3.18 / 5.81 [5.3–6.3] |
| size | open loop, target from 1 reading | 7.04 / 16.96 [12.9–24.1] |
| size | open loop, target from mean of 16 | 6.67 / 16.89 [11.9–23.7] |
| size | one-shot re-localisation (PnP) | 7.12 / 17.99 [13.3–20.8] |
| size | closed loop, 1 look | 3.17 / 5.83 [5.3–6.3] |
| size | closed loop, 2 looks | 2.96 / 5.62 [4.9–6.4] |
| size | closed loop, 3 looks | 3.05 / 6.10 [5.6–6.5] |
| persistent | open loop, target from 1 reading | 6.50 / 18.87 [12.8–23.0] |
| persistent | open loop, target from mean of 16 | 6.44 / 17.70 [12.7–22.2] |
| persistent | one-shot re-localisation (PnP) | 7.28 / 17.90 [13.3–20.9] |
| persistent | closed loop, 1 look | 2.30 / 4.27 [3.6–4.6] |
| persistent | closed loop, 2 looks | 2.31 / 4.38 [3.5–4.7] |
| persistent | closed loop, 3 looks | 2.29 / 4.35 [3.6–4.7] |

n per cell: 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.3° 2.99 looks, 0.0 % failed; size: σ 0.3° 2.95 looks, 0.0 % failed; persistent: σ 0.3° 2.60 looks, 0.0 % failed.

### ±2° zero offsets and ±1 mm link errors, standard calibration, stand-off h = 0 mm

| servo error model | method | σ 0.3° |
|---|---|---|
| independent | open loop, target from 1 reading | 7.21 / 16.98 [13.0–23.4] |
| independent | open loop, target from mean of 16 | 7.15 / 16.90 [13.6–24.9] |
| independent | one-shot re-localisation (PnP) | 7.41 / 17.42 [12.9–20.4] |
| independent | closed loop, 1 look | 3.46 / 11.00 [6.5–15.5] |
| independent | closed loop, 2 looks | 3.48 / 11.00 [6.6–15.5] |
| independent | closed loop, 3 looks | 3.52 / 11.00 [6.9–14.7] |
| size | open loop, target from 1 reading | 7.02 / 16.89 [12.8–23.5] |
| size | open loop, target from mean of 16 | 6.70 / 16.22 [12.2–24.5] |
| size | one-shot re-localisation (PnP) | 7.15 / 17.93 [13.3–20.6] |
| size | closed loop, 1 look | 2.97 / 11.23 [6.2–15.9] |
| size | closed loop, 2 looks | 2.66 / 11.23 [6.3–16.8] |
| size | closed loop, 3 looks | 2.65 / 11.23 [6.2–16.8] |
| persistent | open loop, target from 1 reading | 6.50 / 19.39 [13.1–22.9] |
| persistent | open loop, target from mean of 16 | 6.41 / 18.02 [12.4–22.2] |
| persistent | one-shot re-localisation (PnP) | 7.19 / 17.84 [13.1–20.9] |
| persistent | closed loop, 1 look | 2.42 / 11.13 [5.7–15.9] |
| persistent | closed loop, 2 looks | 2.35 / 11.13 [6.4–16.4] |
| persistent | closed loop, 3 looks | 2.35 / 11.13 [5.8–16.4] |

n per cell: 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.3° 2.98 looks, 16.9 % failed; size: σ 0.3° 2.97 looks, 17.8 % failed; persistent: σ 0.3° 2.74 looks, 18.9 % failed.

### Where p95 < 3 mm is reached (upper end of the 95 % interval < 3 mm), one-shot / closed loop (3 looks)

| truth | stand-off | servo error model | σ 0.3° |
|---|---|---|---|
| both_std | 40 mm | independent | no / no |
| both_std | 40 mm | size | no / no |
| both_std | 40 mm | persistent | no / no |
| both_std | 0 mm | independent | no / no |
| both_std | 0 mm | size | no / no |
| both_std | 0 mm | persistent | no / no |

