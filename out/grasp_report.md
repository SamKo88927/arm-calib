## Grasp-time re-localisation (`evaluate_grasp --experiment reloc`)

Seeds 20, 10 held-out working poses x 3 noise draws each; failed calibrations 0. Rendered query images.
Board A corners detected at the working poses: min 84, median 180. C-board corners at the working poses: 5 of 200 views have >= 8 (max 17). Held-out C-view poses: 10, C corners median 27 (min 0), camera-to-board 185-603 mm.

### target on the table (z = 0): error in mm, median / p95, by joint noise σ (simulation)

| method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° | failures |
|---|---|---|---|---|---|---|
| exact joints (calibration error only) (`calib`) | 0.18 / 0.39 | 0.20 / 0.44 | 0.20 / 0.46 | 0.23 / 0.53 | 0.36 / 0.84 | 0/3000 |
| FK, one joint reading (old e2e) (`fk1`) | 0.90 / 2.33 | 1.75 / 4.70 | 2.68 / 7.08 | 4.32 / 11.55 | 6.25 / 16.75 | 0/3000 |
| FK, mean of 4 readings, pure jitter (`avg4`) | 0.47 / 1.26 | 0.91 / 2.35 | 1.36 / 3.57 | 2.21 / 5.68 | 3.14 / 7.97 | 0/3000 |
| FK, mean of 16 readings, pure jitter (`avg16`) | 0.28 / 0.67 | 0.49 / 1.33 | 0.70 / 1.81 | 1.14 / 2.86 | 1.62 / 4.19 | 0/3000 |
| FK, mean of 16, half the variance per-visit (`mixed16`) | 0.69 / 1.71 | 1.29 / 3.33 | 1.90 / 5.22 | 3.13 / 8.73 | 4.67 / 12.77 | 0/3000 |
| PnP on board A (`pnp_A`) | 0.18 / 0.43 | 0.23 / 0.51 | 0.25 / 0.66 | 0.40 / 0.91 | 0.44 / 0.96 | 0/3000 |
| joint refinement on board A (`fused_A`) | 0.18 / 0.43 | 0.23 / 0.51 | 0.25 / 0.66 | 0.40 / 0.91 | 0.44 / 0.96 | 0/3000 |
| PnP on A, 1.5 px corner noise (`pnp_A_px1.5`) | 0.19 / 0.45 | 0.24 / 0.53 | 0.25 / 0.67 | 0.40 / 0.91 | 0.45 / 0.96 | 0/3000 |
| PnP on A, object hides A within 60 mm (`pnp_A_occluded`) | 0.18 / 0.43 | 0.23 / 0.51 | 0.25 / 0.67 | 0.40 / 0.91 | 0.44 / 0.96 | 0/3000 |
| PnP on a 72 x 72 mm patch of A (`pnp_A_patch`) | 0.22 / 0.59 | 0.27 / 0.67 | 0.28 / 0.78 | 0.43 / 0.99 | 0.48 / 1.06 | 0/3000 |

### target at z = 30 mm: error in mm, median / p95, by joint noise σ (simulation)

| method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° | failures |
|---|---|---|---|---|---|---|
| exact joints (calibration error only) (`calib`) | 0.16 / 0.37 | 0.19 / 0.42 | 0.19 / 0.44 | 0.23 / 0.52 | 0.34 / 0.83 | 0/3000 |
| FK, one joint reading (old e2e) (`fk1`) | 0.86 / 2.25 | 1.67 / 4.49 | 2.55 / 6.88 | 4.10 / 11.12 | 5.98 / 16.22 | 0/3000 |
| FK, mean of 4 readings, pure jitter (`avg4`) | 0.45 / 1.21 | 0.86 / 2.28 | 1.29 / 3.42 | 2.10 / 5.46 | 3.00 / 7.70 | 0/3000 |
| FK, mean of 16 readings, pure jitter (`avg16`) | 0.27 / 0.64 | 0.47 / 1.29 | 0.67 / 1.74 | 1.09 / 2.77 | 1.55 / 4.05 | 0/3000 |
| FK, mean of 16, half the variance per-visit (`mixed16`) | 0.66 / 1.64 | 1.24 / 3.22 | 1.82 / 5.01 | 2.97 / 8.47 | 4.45 / 12.31 | 0/3000 |
| PnP on board A (`pnp_A`) | 0.17 / 0.43 | 0.22 / 0.49 | 0.24 / 0.66 | 0.40 / 0.89 | 0.44 / 0.95 | 0/3000 |
| joint refinement on board A (`fused_A`) | 0.17 / 0.42 | 0.22 / 0.49 | 0.24 / 0.66 | 0.40 / 0.89 | 0.44 / 0.95 | 0/3000 |
| PnP on A, 1.5 px corner noise (`pnp_A_px1.5`) | 0.18 / 0.45 | 0.23 / 0.52 | 0.25 / 0.67 | 0.41 / 0.90 | 0.44 / 0.96 | 0/3000 |
| PnP on A, object hides A within 60 mm (`pnp_A_occluded`) | 0.17 / 0.43 | 0.22 / 0.50 | 0.24 / 0.67 | 0.40 / 0.89 | 0.45 / 0.95 | 0/3000 |
| PnP on a 72 x 72 mm patch of A (`pnp_A_patch`) | 0.23 / 0.62 | 0.28 / 0.69 | 0.29 / 0.78 | 0.44 / 0.97 | 0.49 / 1.08 | 0/3000 |

### tool-centre-point position: error in mm, median / p95, by joint noise σ (simulation)

| method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° | failures |
|---|---|---|---|---|---|---|
| exact joints (calibration error only) (`calib`) | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | 0/3000 |
| FK, one joint reading (old e2e) (`fk1`) | 0.57 / 1.26 | 1.18 / 2.54 | 1.79 / 3.89 | 2.79 / 6.31 | 3.93 / 8.81 | 0/3000 |
| FK, mean of 4 readings, pure jitter (`avg4`) | 0.28 / 0.66 | 0.57 / 1.24 | 0.90 / 1.94 | 1.42 / 3.02 | 1.97 / 4.25 | 0/3000 |
| FK, mean of 16 readings, pure jitter (`avg16`) | 0.14 / 0.31 | 0.30 / 0.63 | 0.45 / 0.93 | 0.71 / 1.52 | 1.02 / 2.16 | 0/3000 |
| FK, mean of 16, half the variance per-visit (`mixed16`) | 0.44 / 0.90 | 0.81 / 1.88 | 1.28 / 2.75 | 2.14 / 4.52 | 3.02 / 6.60 | 0/3000 |
| PnP on board A (`pnp_A`) | 0.16 / 0.31 | 0.20 / 0.38 | 0.24 / 0.49 | 0.33 / 0.69 | 0.40 / 0.80 | 0/3000 |
| joint refinement on board A (`fused_A`) | 0.15 / 0.25 | 0.18 / 0.34 | 0.22 / 0.46 | 0.33 / 0.65 | 0.40 / 0.77 | 0/3000 |
| PnP on A, 1.5 px corner noise (`pnp_A_px1.5`) | 0.30 / 0.61 | 0.32 / 0.65 | 0.35 / 0.73 | 0.43 / 0.92 | 0.47 / 0.89 | 0/3000 |
| PnP on A, object hides A within 60 mm (`pnp_A_occluded`) | 0.18 / 0.36 | 0.22 / 0.42 | 0.26 / 0.52 | 0.35 / 0.68 | 0.42 / 0.80 | 0/3000 |
| PnP on a 72 x 72 mm patch of A (`pnp_A_patch`) | 0.59 / 1.48 | 0.60 / 1.67 | 0.60 / 1.56 | 0.65 / 1.53 | 0.73 / 1.85 | 0/3000 |

### C landmarks, held-out C-view poses: points in the board plane within 100 mm of its centre, mm, median / p95 (simulation)

| method | metric | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° | failures |
|---|---|---|---|---|---|---|---|
| `fk1_C` | plane | 1.47 / 3.90 | 2.87 / 7.64 | 3.88 / 10.74 | 6.52 / 19.26 | 9.66 / 25.64 | 0/3000 |
| `fk1_C` | tcp | 0.79 / 1.72 | 1.52 / 3.38 | 2.26 / 4.95 | 3.86 / 8.00 | 5.32 / 11.17 | 0/3000 |
| `pnp_C` | plane | 0.36 / 1.07 | 0.47 / 1.44 | 0.46 / 1.90 | 0.79 / 2.10 | 0.83 / 4.24 | 45/3000 |
| `pnp_C` | tcp | 0.62 / 1.90 | 0.70 / 2.00 | 0.73 / 2.80 | 0.90 / 2.68 | 0.94 / 3.58 | 45/3000 |
| `fused_C` | plane | 0.35 / 1.05 | 0.46 / 1.41 | 0.46 / 1.87 | 0.79 / 2.11 | 0.83 / 4.14 | 45/3000 |
| `fused_C` | tcp | 0.30 / 0.63 | 0.42 / 1.07 | 0.43 / 1.69 | 0.68 / 2.01 | 0.73 / 3.37 | 45/3000 |

### By camera-to-target range (C-view poses, all σ pooled; working poses for board A), mm, median / p95

| method | 0-300 mm | 300-450 mm | 450- mm |
|---|---|---|---|
| `fk1_C` | 3.17 / 13.36 (n=236520) | 4.10 / 17.27 (n=370425) | 4.68 / 21.44 (n=218370) |
| `pnp_C` | 0.47 / 1.83 (n=234810) | 0.51 / 1.69 (n=368505) | 0.68 / 2.08 (n=218370) |
| `fused_C` | 0.47 / 1.84 (n=234810) | 0.50 / 1.66 (n=368505) | 0.67 / 2.07 (n=218370) |
| `pnp_A` | 0.27 / 0.79 (n=764280) | 0.42 / 1.09 (n=14310) | n/a |
| `pnp_A_patch` | 0.31 / 0.89 (n=764280) | 0.51 / 1.28 (n=14310) | n/a |

## Systematic arm errors (`evaluate_grasp --experiment kin`)

Seeds 20. Truth: joint zero offsets uniform ±2.0° on all five joints, link positions ±1.0 mm per axis. Score = where the tool really lands when commanded to the estimated target (vertical tool, roll 0), held-out working poses x 3 draws, targets at z = 0 and 30 mm pooled.
Failed calibrations: 0.

| truth | joint σ | pipeline | landing, exact query joints | landing, FK of 1 reading | landing, PnP on A | offset error deg (shoulder, elbow, wrist pitch): median |abs| / p95 |abs| |
|---|---|---|---|---|---|---|
| nominal | 0.0° | std | 0.16 / 0.37 | 0.16 / 0.37 | 0.17 / 0.39 | - |
| nominal | 0.0° | est | 0.23 / 0.46 | 0.23 / 0.46 | 0.20 / 0.44 | 0.029, 0.059 / 0.022, 0.077 / 0.022, 0.070 |
| nominal | 0.0° | estl | 0.29 / 0.69 | 0.29 / 0.69 | 0.26 / 0.64 | 0.040, 0.080 / 0.034, 0.077 / 0.036, 0.107 |
| nominal | 0.3° | std | 0.19 / 0.41 | 2.56 / 6.66 | 0.25 / 0.65 | - |
| nominal | 0.3° | est | 0.41 / 1.00 | 2.64 / 6.70 | 0.48 / 1.05 | 0.039, 0.142 / 0.065, 0.145 / 0.063, 0.180 |
| nominal | 0.3° | estl | 0.44 / 1.31 | 2.65 / 6.78 | 0.52 / 1.23 | 0.077, 0.274 / 0.066, 0.224 / 0.070, 0.366 |
| offsets | 0.0° | std | 6.49 / 15.56 | 6.49 / 15.56 | 7.13 / 13.21 | - |
| offsets | 0.0° | est | 0.22 / 0.44 | 0.22 / 0.44 | 0.20 / 0.42 | 0.031, 0.065 / 0.033, 0.070 / 0.021, 0.068 |
| offsets | 0.0° | estl | 0.29 / 0.63 | 0.29 / 0.63 | 0.26 / 0.56 | 0.036, 0.103 / 0.054, 0.103 / 0.057, 0.165 |
| offsets | 0.3° | std | 6.47 / 15.57 | 7.02 / 16.41 | 7.22 / 13.15 | - |
| offsets | 0.3° | est | 0.41 / 1.03 | 2.70 / 6.96 | 0.47 / 1.09 | 0.042, 0.106 / 0.067, 0.193 / 0.094, 0.232 |
| offsets | 0.3° | estl | 0.57 / 1.51 | 2.75 / 6.96 | 0.59 / 1.47 | 0.082, 0.199 / 0.085, 0.344 / 0.140, 0.474 |
| links | 0.0° | std | 1.27 / 3.21 | 1.27 / 3.21 | 1.53 / 3.76 | - |
| links | 0.0° | est | 1.25 / 3.61 | 1.25 / 3.61 | 1.08 / 3.73 | 0.202, 0.449 / 0.391, 0.642 / 0.165, 0.585 |
| links | 0.0° | estl | 0.95 / 2.15 | 0.95 / 2.15 | 0.94 / 2.15 | 0.045, 0.087 / 0.028, 0.069 / 0.058, 0.108 |
| links | 0.3° | std | 1.27 / 3.19 | 3.15 / 7.37 | 1.64 / 3.79 | - |
| links | 0.3° | est | 1.29 / 3.35 | 3.15 / 7.63 | 1.16 / 3.53 | 0.112, 0.431 / 0.333, 0.674 / 0.169, 0.603 |
| links | 0.3° | estl | 1.16 / 2.40 | 2.92 / 7.30 | 1.13 / 2.35 | 0.068, 0.190 / 0.128, 0.255 / 0.165, 0.367 |
| both | 0.0° | std | 7.14 / 16.13 | 7.14 / 16.13 | 7.13 / 13.64 | - |
| both | 0.0° | est | 1.31 / 3.83 | 1.31 / 3.83 | 1.15 / 3.93 | 0.232, 0.442 / 0.415, 0.670 / 0.203, 0.541 |
| both | 0.0° | estl | 1.13 / 2.34 | 1.13 / 2.34 | 1.12 / 2.31 | 0.039, 0.085 / 0.068, 0.121 / 0.063, 0.142 |
| both | 0.3° | std | 7.15 / 16.12 | 7.67 / 17.40 | 7.14 / 13.73 | - |
| both | 0.3° | est | 1.39 / 3.37 | 3.09 / 7.25 | 1.25 / 3.41 | 0.196, 0.381 / 0.374, 0.735 / 0.198, 0.589 |
| both | 0.3° | estl | 1.40 / 2.39 | 2.96 / 7.07 | 1.31 / 2.31 | 0.072, 0.167 / 0.049, 0.186 / 0.137, 0.283 |

### Link-position recovery (`estl`), |estimate - identifiable equivalent of the truth|, mm, median / p95

The identifiable equivalent reproduces the true camera poses to 3.3e-16 m (max over seeds and scenarios). Its own size (|value|, median / p95 over seeds, links and both scenarios): link2_x 0.36 / 0.85, link2_y 0.64 / 1.50, link3_x 0.73 / 1.00, link4_y 0.50 / 0.96, link5_x 0.42 / 0.88.

| truth | joint σ | link2_x | link2_y | link3_x | link4_y | link5_x |
|---|---|---|---|---|---|---|
| nominal | 0.0° | 0.17 / 0.39 | 0.05 / 0.11 | 0.18 / 0.39 | 0.11 / 0.36 | 0.11 / 0.23 |
| nominal | 0.3° | 0.17 / 0.43 | 0.09 / 0.35 | 0.29 / 1.20 | 0.27 / 0.65 | 0.19 / 0.90 |
| offsets | 0.0° | 0.12 / 0.29 | 0.05 / 0.20 | 0.32 / 0.45 | 0.19 / 0.31 | 0.12 / 0.38 |
| offsets | 0.3° | 0.16 / 0.74 | 0.12 / 0.24 | 0.35 / 0.83 | 0.19 / 0.41 | 0.25 / 0.94 |
| links | 0.0° | 0.16 / 0.38 | 0.07 / 0.26 | 0.20 / 0.49 | 0.14 / 0.40 | 0.11 / 0.27 |
| links | 0.3° | 0.29 / 0.55 | 0.09 / 0.19 | 0.26 / 0.86 | 0.20 / 0.60 | 0.28 / 0.69 |
| both | 0.0° | 0.12 / 0.40 | 0.09 / 0.27 | 0.24 / 0.60 | 0.07 / 0.35 | 0.13 / 0.37 |
| both | 0.3° | 0.23 / 0.53 | 0.08 / 0.28 | 0.55 / 1.00 | 0.23 / 0.60 | 0.25 / 0.60 |
