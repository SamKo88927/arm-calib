## Closed-loop final approach (`arm_calib.closed_loop`): RUN 1, superseded

**Run 1 on seeds 0–19: wrist roll fixed at 0 and the standard calibration in every scenario (also for the systematic-error truth). Superseded by `closed_loop_report.md` (seeds 20–39); see TECH_REPORT.md section 2.4.**

Seeds 0-19; per (seed, σ) 20 targets (held-out look poses x 2), each run under every servo error model; failed calibrations: 0; targets that left the image at the look pose (dropped from every row): 1. Stop tolerance 0.5 mm, up to 3 looks. Final tool-centre point vs. true target, 3D, mm: median / p95 [95 % bootstrap interval of the p95 over seeds] (simulation).

### nominal arm, standard calibration, stand-off h = 40 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.17 / 2.69 [2.4–2.9] | 1.99 / 4.48 [4.2–4.8] | 3.10 / 7.36 [6.9–7.9] | 5.08 / 11.73 [10.5–12.6] | 6.79 / 16.80 [15.5–18.8] |
| independent | open loop, target from mean of 16 | 0.95 / 2.16 [2.1–2.4] | 1.68 / 3.81 [3.5–4.4] | 2.41 / 5.63 [5.2–6.0] | 4.32 / 9.79 [8.6–10.5] | 5.45 / 12.10 [11.1–13.0] |
| independent | one-shot re-localisation (PnP) | 0.69 / 1.36 [1.3–1.4] | 1.07 / 2.19 [2.1–2.3] | 1.56 / 3.07 [3.0–3.3] | 2.56 / 4.92 [4.6–5.1] | 3.29 / 7.29 [6.4–7.8] |
| independent | closed loop, 1 look | 0.85 / 1.74 [1.6–1.9] | 1.38 / 3.14 [2.8–3.3] | 2.14 / 4.64 [4.4–5.0] | 3.42 / 7.11 [6.7–7.5] | 4.51 / 9.41 [9.0–10.1] |
| independent | closed loop, 2 looks | 0.87 / 1.67 [1.6–1.8] | 1.41 / 2.98 [2.8–3.2] | 1.99 / 4.10 [3.8–4.4] | 3.57 / 7.04 [6.6–7.4] | 4.56 / 8.98 [8.6–9.7] |
| independent | closed loop, 3 looks | 0.81 / 1.68 [1.6–1.7] | 1.47 / 3.20 [3.0–3.4] | 1.92 / 3.96 [3.7–4.3] | 3.38 / 6.85 [6.4–7.8] | 4.59 / 9.69 [9.1–10.2] |
| size | open loop, target from 1 reading | 1.12 / 2.50 [2.3–2.6] | 2.00 / 4.69 [4.4–5.3] | 3.21 / 7.46 [6.5–8.4] | 4.73 / 11.37 [10.5–12.5] | 6.64 / 15.75 [14.2–18.0] |
| size | open loop, target from mean of 16 | 0.95 / 1.98 [1.8–2.1] | 1.59 / 3.42 [3.2–3.7] | 2.59 / 5.81 [5.3–6.0] | 3.83 / 8.58 [7.7–9.6] | 5.43 / 12.15 [11.5–13.1] |
| size | one-shot re-localisation (PnP) | 0.68 / 1.34 [1.3–1.5] | 1.11 / 2.00 [2.0–2.1] | 1.56 / 3.32 [3.0–3.4] | 2.55 / 5.25 [4.9–5.6] | 3.45 / 7.09 [6.8–7.6] |
| size | closed loop, 1 look | 0.78 / 1.80 [1.6–1.9] | 1.33 / 2.81 [2.5–2.9] | 1.83 / 4.18 [3.8–4.5] | 2.81 / 6.56 [6.2–7.1] | 4.26 / 9.66 [9.0–11.2] |
| size | closed loop, 2 looks | 0.78 / 1.59 [1.5–1.6] | 1.27 / 2.67 [2.5–3.0] | 1.75 / 3.58 [3.4–3.9] | 2.65 / 6.20 [5.9–7.2] | 3.89 / 8.82 [8.1–9.6] |
| size | closed loop, 3 looks | 0.75 / 1.62 [1.5–1.7] | 1.21 / 2.83 [2.5–3.1] | 1.77 / 3.79 [3.6–4.2] | 2.64 / 6.27 [5.8–7.3] | 3.88 / 9.16 [8.5–9.9] |
| persistent | open loop, target from 1 reading | 0.88 / 1.98 [1.8–2.1] | 1.50 / 3.54 [3.3–3.8] | 2.22 / 5.13 [4.6–5.4] | 3.58 / 8.63 [7.7–10.1] | 5.13 / 12.26 [11.6–13.0] |
| persistent | open loop, target from mean of 16 | 0.63 / 1.36 [1.3–1.4] | 0.96 / 2.04 [1.8–2.2] | 1.34 / 2.84 [2.6–3.1] | 1.95 / 4.50 [4.2–4.9] | 2.93 / 6.85 [6.3–7.4] |
| persistent | one-shot re-localisation (PnP) | 0.66 / 1.41 [1.3–1.5] | 1.08 / 2.32 [2.2–2.5] | 1.59 / 3.17 [2.9–3.4] | 2.49 / 4.96 [4.7–5.3] | 3.56 / 7.37 [6.8–8.1] |
| persistent | closed loop, 1 look | 0.63 / 1.20 [1.1–1.3] | 0.65 / 1.27 [1.1–1.5] | 0.67 / 1.57 [1.4–2.0] | 0.73 / 2.03 [1.4–2.9] | 0.80 / 3.70 [1.8–4.2] |
| persistent | closed loop, 2 looks | 0.60 / 1.18 [1.1–1.2] | 0.63 / 1.32 [1.1–1.4] | 0.70 / 1.41 [1.2–1.9] | 0.71 / 2.26 [1.5–2.9] | 0.82 / 3.54 [1.9–4.4] |
| persistent | closed loop, 3 looks | 0.62 / 1.24 [1.1–1.3] | 0.61 / 1.35 [1.2–1.5] | 0.64 / 1.53 [1.3–1.9] | 0.69 / 2.17 [1.4–2.7] | 0.83 / 3.80 [2.0–4.4] |

n per cell: 400, 400, 400, 399, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.44 looks, 13.6 % failed, σ 0.2° 2.78 looks, 12.2 % failed, σ 0.3° 2.90 looks, 11.9 % failed, σ 0.5° 2.98 looks, 12.4 % failed, σ 0.7° 3.00 looks, 12.3 % failed; size: σ 0.1° 2.31 looks, 14.3 % failed, σ 0.2° 2.66 looks, 12.6 % failed, σ 0.3° 2.84 looks, 12.0 % failed, σ 0.5° 2.98 looks, 11.7 % failed, σ 0.7° 2.99 looks, 11.6 % failed; persistent: σ 0.1° 2.27 looks, 14.5 % failed, σ 0.2° 2.54 looks, 13.2 % failed, σ 0.3° 2.62 looks, 13.0 % failed, σ 0.5° 2.59 looks, 12.9 % failed, σ 0.7° 2.63 looks, 13.5 % failed.

### nominal arm, standard calibration, stand-off h = 0 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.08 / 2.51 [2.3–2.7] | 1.96 / 5.03 [4.5–5.3] | 3.06 / 7.33 [6.5–7.6] | 4.78 / 11.67 [10.6–12.8] | 6.91 / 16.73 [15.3–17.7] |
| independent | open loop, target from mean of 16 | 0.90 / 1.95 [1.9–2.1] | 1.63 / 4.00 [3.5–4.6] | 2.49 / 5.41 [4.8–6.0] | 3.99 / 9.79 [8.8–10.7] | 5.72 / 12.85 [11.7–14.1] |
| independent | one-shot re-localisation (PnP) | 0.66 / 1.27 [1.1–1.3] | 1.02 / 2.10 [1.9–2.4] | 1.49 / 3.31 [3.0–3.6] | 2.49 / 5.05 [4.7–5.5] | 3.52 / 7.22 [6.8–7.6] |
| independent | closed loop, 1 look | 0.69 / 1.68 [1.5–1.8] | 1.21 / 2.83 [2.5–2.9] | 1.89 / 4.15 [3.9–4.5] | 2.98 / 6.48 [6.0–7.2] | 4.12 / 9.12 [8.2–9.7] |
| independent | closed loop, 2 looks | 0.64 / 1.57 [1.4–1.8] | 1.16 / 2.58 [2.5–2.8] | 1.78 / 3.76 [3.5–4.2] | 3.00 / 6.57 [6.0–6.9] | 4.22 / 9.11 [8.6–9.7] |
| independent | closed loop, 3 looks | 0.60 / 1.46 [1.3–1.7] | 1.20 / 2.79 [2.5–3.1] | 1.81 / 4.18 [3.7–4.3] | 3.17 / 6.79 [6.5–7.3] | 4.26 / 8.70 [8.3–9.7] |
| size | open loop, target from 1 reading | 1.10 / 2.42 [2.3–2.6] | 1.98 / 4.94 [4.6–5.3] | 3.07 / 7.56 [6.8–8.2] | 4.48 / 12.51 [10.9–13.6] | 7.03 / 14.79 [13.9–15.8] |
| size | open loop, target from mean of 16 | 0.92 / 1.97 [1.8–2.0] | 1.63 / 3.67 [3.3–4.0] | 2.58 / 5.38 [5.0–6.2] | 3.74 / 8.92 [7.9–9.9] | 5.70 / 12.35 [11.5–12.9] |
| size | one-shot re-localisation (PnP) | 0.67 / 1.36 [1.2–1.5] | 1.07 / 2.12 [1.9–2.2] | 1.60 / 3.39 [3.1–3.5] | 2.44 / 4.92 [4.7–5.3] | 3.40 / 7.40 [6.8–8.2] |
| size | closed loop, 1 look | 0.59 / 1.30 [1.2–1.4] | 0.88 / 2.05 [1.9–2.2] | 1.34 / 3.23 [2.7–3.5] | 2.24 / 4.81 [4.4–5.1] | 3.29 / 7.77 [7.1–8.2] |
| size | closed loop, 2 looks | 0.54 / 1.30 [1.2–1.4] | 0.76 / 1.98 [1.8–2.1] | 1.20 / 2.75 [2.6–3.2] | 2.01 / 4.66 [4.1–4.9] | 2.96 / 7.62 [6.6–8.1] |
| size | closed loop, 3 looks | 0.50 / 1.30 [1.1–1.4] | 0.72 / 1.79 [1.7–2.0] | 1.06 / 2.69 [2.4–3.1] | 1.94 / 4.56 [4.3–4.9] | 3.11 / 7.64 [7.1–8.2] |
| persistent | open loop, target from 1 reading | 0.83 / 1.96 [1.7–2.1] | 1.48 / 3.58 [3.3–3.8] | 2.14 / 5.30 [4.7–5.9] | 3.51 / 8.47 [7.7–9.7] | 5.14 / 12.20 [11.9–12.9] |
| persistent | open loop, target from mean of 16 | 0.60 / 1.28 [1.1–1.4] | 0.93 / 2.02 [1.9–2.1] | 1.33 / 2.96 [2.7–3.1] | 1.94 / 4.48 [4.3–4.9] | 2.94 / 6.79 [6.1–7.6] |
| persistent | one-shot re-localisation (PnP) | 0.65 / 1.29 [1.2–1.4] | 1.08 / 2.25 [2.1–2.4] | 1.62 / 3.23 [2.8–3.5] | 2.44 / 4.88 [4.7–5.2] | 3.57 / 7.43 [6.7–7.9] |
| persistent | closed loop, 1 look | 0.55 / 1.18 [1.1–1.4] | 0.70 / 1.79 [1.6–2.1] | 0.77 / 2.52 [2.2–2.8] | 0.79 / 4.12 [3.7–4.6] | 0.86 / 5.90 [5.0–7.1] |
| persistent | closed loop, 2 looks | 0.50 / 1.22 [1.0–1.4] | 0.59 / 1.79 [1.6–2.1] | 0.68 / 2.52 [2.2–2.9] | 0.72 / 4.12 [3.7–4.6] | 0.79 / 5.90 [5.0–7.1] |
| persistent | closed loop, 3 looks | 0.47 / 1.12 [1.0–1.3] | 0.56 / 1.79 [1.6–2.1] | 0.60 / 2.52 [2.2–2.9] | 0.64 / 4.12 [3.7–4.4] | 0.75 / 5.90 [5.0–7.1] |

n per cell: 400, 400, 400, 399, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.58 looks, 45.3 % failed, σ 0.2° 2.84 looks, 41.8 % failed, σ 0.3° 2.94 looks, 41.6 % failed, σ 0.5° 2.99 looks, 41.2 % failed, σ 0.7° 2.99 looks, 42.8 % failed; size: σ 0.1° 2.50 looks, 46.9 % failed, σ 0.2° 2.76 looks, 43.2 % failed, σ 0.3° 2.90 looks, 40.3 % failed, σ 0.5° 2.99 looks, 40.0 % failed, σ 0.7° 3.00 looks, 41.4 % failed; persistent: σ 0.1° 2.53 looks, 46.2 % failed, σ 0.2° 2.71 looks, 42.7 % failed, σ 0.3° 2.73 looks, 43.1 % failed, σ 0.5° 2.71 looks, 43.4 % failed, σ 0.7° 2.72 looks, 43.9 % failed.

### ±2° zero offsets and ±1 mm link errors, standard calibration, stand-off h = 40 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 6.59 / 14.93 [11.8–16.4] | 6.88 / 14.78 [11.7–16.4] | 7.26 / 15.88 [13.6–19.3] | 7.95 / 19.12 [17.2–21.3] | 9.57 / 21.85 [19.8–23.8] |
| independent | open loop, target from mean of 16 | 6.59 / 14.90 [11.1–16.7] | 6.75 / 14.59 [11.8–16.6] | 6.80 / 14.79 [12.3–17.7] | 7.76 / 17.98 [14.5–20.4] | 8.36 / 18.02 [16.6–19.7] |
| independent | one-shot re-localisation (PnP) | 7.15 / 13.61 [11.4–14.4] | 7.32 / 13.42 [11.3–14.7] | 7.40 / 13.93 [11.3–15.1] | 7.88 / 15.02 [12.4–16.8] | 8.13 / 14.71 [13.5–15.9] |
| independent | closed loop, 1 look | 2.69 / 9.13 [6.1–10.6] | 3.13 / 8.84 [5.9–9.9] | 3.58 / 8.64 [6.3–10.7] | 4.57 / 9.56 [8.1–10.5] | 5.84 / 12.79 [10.4–13.7] |
| independent | closed loop, 2 looks | 2.61 / 9.34 [6.1–10.4] | 3.06 / 8.39 [5.9–11.2] | 3.56 / 8.10 [6.5–10.5] | 4.81 / 9.88 [8.6–11.6] | 6.02 / 11.90 [10.6–12.6] |
| independent | closed loop, 3 looks | 2.74 / 9.05 [5.8–10.7] | 3.08 / 8.12 [6.2–11.3] | 3.53 / 8.69 [6.7–10.4] | 4.77 / 10.33 [8.4–11.7] | 5.87 / 11.61 [10.6–12.7] |
| size | open loop, target from 1 reading | 6.66 / 14.73 [11.4–16.8] | 6.77 / 15.88 [12.5–17.2] | 7.26 / 16.37 [12.8–17.3] | 8.29 / 18.55 [16.1–21.9] | 9.35 / 21.86 [18.5–24.2] |
| size | open loop, target from mean of 16 | 6.74 / 14.62 [11.4–16.7] | 6.75 / 15.28 [11.9–17.2] | 7.16 / 15.11 [12.1–16.2] | 7.46 / 16.21 [14.3–18.2] | 8.41 / 19.00 [16.7–20.8] |
| size | one-shot re-localisation (PnP) | 7.09 / 13.26 [11.3–14.4] | 7.23 / 13.34 [11.5–13.8] | 7.43 / 13.33 [11.6–15.1] | 7.82 / 14.54 [12.3–16.7] | 7.87 / 15.46 [12.9–16.6] |
| size | closed loop, 1 look | 2.63 / 8.61 [5.8–10.5] | 2.83 / 8.35 [6.1–10.2] | 3.25 / 9.27 [6.6–10.8] | 4.45 / 10.11 [8.8–11.6] | 5.29 / 11.64 [10.8–12.5] |
| size | closed loop, 2 looks | 2.69 / 9.24 [5.8–10.1] | 2.97 / 7.88 [6.0–10.5] | 3.27 / 8.66 [6.3–10.0] | 4.25 / 9.96 [8.3–10.6] | 5.22 / 11.91 [10.9–13.4] |
| size | closed loop, 3 looks | 2.70 / 8.97 [5.8–10.5] | 2.97 / 8.72 [6.1–10.5] | 3.24 / 8.88 [6.4–11.3] | 4.24 / 9.93 [8.3–11.0] | 5.33 / 11.71 [10.6–12.5] |
| persistent | open loop, target from 1 reading | 6.52 / 14.83 [11.5–16.6] | 6.63 / 15.58 [12.5–16.8] | 6.80 / 15.62 [12.7–18.2] | 7.33 / 15.71 [13.7–17.4] | 8.62 / 18.23 [16.9–19.6] |
| persistent | open loop, target from mean of 16 | 6.65 / 14.74 [11.5–17.0] | 6.65 / 15.25 [10.9–17.1] | 6.60 / 15.51 [11.4–17.8] | 6.71 / 14.47 [12.5–16.6] | 7.09 / 15.93 [13.3–17.3] |
| persistent | one-shot re-localisation (PnP) | 7.17 / 13.25 [11.3–14.5] | 7.33 / 13.31 [11.5–15.3] | 7.30 / 13.96 [11.7–15.2] | 7.82 / 13.77 [11.9–14.6] | 8.40 / 15.00 [13.3–15.8] |
| persistent | closed loop, 1 look | 2.62 / 8.77 [5.9–10.9] | 2.69 / 9.17 [5.3–11.2] | 2.58 / 8.16 [5.1–9.7] | 2.54 / 8.11 [5.8–10.7] | 2.78 / 9.51 [6.1–12.1] |
| persistent | closed loop, 2 looks | 2.61 / 8.70 [5.8–10.5] | 2.61 / 8.95 [5.5–11.1] | 2.53 / 8.18 [5.4–9.8] | 2.45 / 7.92 [6.2–10.3] | 2.70 / 9.64 [6.4–12.5] |
| persistent | closed loop, 3 looks | 2.61 / 9.42 [6.3–10.8] | 2.60 / 9.17 [5.5–11.4] | 2.57 / 8.06 [5.5–9.6] | 2.40 / 8.20 [5.9–10.7] | 2.70 / 9.46 [6.4–11.7] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.89 looks, 11.2 % failed, σ 0.2° 2.96 looks, 11.1 % failed, σ 0.3° 2.99 looks, 10.6 % failed, σ 0.5° 3.00 looks, 11.3 % failed, σ 0.7° 3.00 looks, 11.3 % failed; size: σ 0.1° 2.79 looks, 11.7 % failed, σ 0.2° 2.91 looks, 11.2 % failed, σ 0.3° 2.94 looks, 11.0 % failed, σ 0.5° 3.00 looks, 11.7 % failed, σ 0.7° 3.00 looks, 11.2 % failed; persistent: σ 0.1° 2.65 looks, 12.2 % failed, σ 0.2° 2.67 looks, 12.4 % failed, σ 0.3° 2.71 looks, 12.5 % failed, σ 0.5° 2.68 looks, 11.8 % failed, σ 0.7° 2.72 looks, 12.3 % failed.

### ±2° zero offsets and ±1 mm link errors, standard calibration, stand-off h = 0 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 6.70 / 15.03 [11.6–16.3] | 6.67 / 15.27 [12.3–15.8] | 7.09 / 15.95 [13.0–19.3] | 8.29 / 19.38 [16.0–21.0] | 9.58 / 20.94 [18.9–22.5] |
| independent | open loop, target from mean of 16 | 6.68 / 14.40 [12.0–16.7] | 6.59 / 14.73 [11.9–16.1] | 7.05 / 14.84 [13.1–17.3] | 7.85 / 17.29 [14.2–20.2] | 8.73 / 17.94 [16.6–19.9] |
| independent | one-shot re-localisation (PnP) | 7.18 / 13.17 [11.4–14.4] | 7.21 / 13.34 [11.6–14.2] | 7.70 / 13.55 [11.6–15.4] | 7.75 / 13.94 [12.3–15.6] | 8.06 / 15.42 [13.3–16.5] |
| independent | closed loop, 1 look | 3.33 / 11.60 [7.5–13.7] | 3.69 / 11.66 [8.1–13.8] | 4.08 / 10.92 [8.5–14.9] | 5.14 / 11.61 [9.7–13.8] | 6.47 / 13.27 [11.2–15.3] |
| independent | closed loop, 2 looks | 3.33 / 11.60 [7.6–13.7] | 3.67 / 11.66 [7.9–13.8] | 4.24 / 10.92 [8.7–15.3] | 5.53 / 11.82 [10.7–13.7] | 6.52 / 13.39 [12.0–15.3] |
| independent | closed loop, 3 looks | 3.35 / 11.60 [7.6–13.7] | 3.65 / 11.66 [8.1–13.8] | 4.05 / 10.92 [8.7–14.8] | 5.30 / 11.55 [10.0–13.7] | 6.22 / 13.27 [11.2–15.3] |
| size | open loop, target from 1 reading | 6.74 / 14.81 [11.6–17.0] | 6.84 / 15.52 [12.6–17.5] | 7.42 / 16.08 [13.1–17.4] | 8.22 / 17.88 [16.1–22.3] | 9.68 / 20.81 [18.9–23.1] |
| size | open loop, target from mean of 16 | 6.86 / 14.59 [11.5–17.0] | 6.90 / 15.42 [12.5–17.1] | 7.36 / 14.95 [12.1–17.5] | 7.95 / 16.11 [14.3–17.9] | 8.99 / 18.55 [16.9–22.0] |
| size | one-shot re-localisation (PnP) | 7.18 / 13.51 [11.5–14.5] | 7.31 / 12.97 [11.5–14.5] | 7.61 / 13.69 [11.4–14.6] | 7.97 / 13.81 [12.0–15.1] | 7.98 / 14.52 [12.6–15.6] |
| size | closed loop, 1 look | 3.30 / 11.35 [7.5–14.4] | 3.37 / 11.48 [7.6–14.3] | 3.84 / 11.41 [8.1–13.8] | 4.59 / 12.04 [9.6–13.7] | 5.41 / 12.85 [9.8–14.1] |
| size | closed loop, 2 looks | 3.25 / 11.35 [7.5–14.4] | 3.39 / 11.48 [7.7–14.3] | 3.60 / 11.41 [8.5–13.8] | 4.37 / 12.04 [9.3–13.7] | 5.03 / 12.75 [10.3–14.1] |
| size | closed loop, 3 looks | 3.22 / 11.35 [7.5–14.4] | 3.31 / 11.48 [7.6–14.3] | 3.61 / 11.41 [8.4–13.8] | 4.10 / 12.04 [9.4–13.7] | 4.98 / 12.54 [9.7–14.0] |
| persistent | open loop, target from 1 reading | 6.62 / 14.44 [11.2–17.1] | 6.67 / 15.51 [11.8–16.8] | 6.91 / 15.74 [12.8–18.0] | 7.34 / 15.74 [13.6–17.5] | 8.57 / 18.15 [16.3–19.5] |
| persistent | open loop, target from mean of 16 | 6.66 / 14.54 [11.2–17.1] | 6.63 / 15.24 [10.8–17.4] | 6.70 / 15.44 [11.3–17.5] | 6.74 / 14.57 [12.5–16.2] | 7.21 / 16.11 [13.1–17.3] |
| persistent | one-shot re-localisation (PnP) | 7.29 / 13.21 [11.2–14.4] | 7.36 / 13.59 [11.4–14.6] | 7.38 / 13.74 [11.8–15.7] | 7.86 / 13.87 [12.1–15.0] | 8.52 / 15.20 [13.4–16.0] |
| persistent | closed loop, 1 look | 3.29 / 10.92 [7.6–13.7] | 3.30 / 11.73 [8.0–14.1] | 3.40 / 11.27 [8.3–14.9] | 3.23 / 11.63 [9.1–13.4] | 3.56 / 12.79 [9.7–15.3] |
| persistent | closed loop, 2 looks | 3.28 / 10.92 [7.6–13.7] | 3.30 / 11.73 [8.0–14.1] | 3.36 / 11.27 [8.2–14.9] | 3.23 / 11.63 [9.1–13.4] | 3.62 / 12.79 [10.1–15.3] |
| persistent | closed loop, 3 looks | 3.23 / 10.92 [7.7–13.7] | 3.27 / 11.73 [8.0–14.1] | 3.37 / 11.27 [8.2–14.9] | 3.22 / 11.63 [9.0–13.4] | 3.55 / 12.79 [10.1–15.3] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.93 looks, 38.3 % failed, σ 0.2° 2.96 looks, 38.4 % failed, σ 0.3° 2.99 looks, 38.8 % failed, σ 0.5° 3.00 looks, 38.1 % failed, σ 0.7° 3.00 looks, 39.2 % failed; size: σ 0.1° 2.90 looks, 39.1 % failed, σ 0.2° 2.94 looks, 38.0 % failed, σ 0.3° 2.96 looks, 38.3 % failed, σ 0.5° 2.99 looks, 38.4 % failed, σ 0.7° 3.00 looks, 39.9 % failed; persistent: σ 0.1° 2.81 looks, 40.6 % failed, σ 0.2° 2.84 looks, 39.9 % failed, σ 0.3° 2.81 looks, 40.7 % failed, σ 0.5° 2.79 looks, 41.1 % failed, σ 0.7° 2.85 looks, 40.8 % failed.

### Where p95 < 3 mm is reached (upper end of the 95 % interval < 3 mm), one-shot / closed loop (3 looks)

| truth | stand-off | servo error model | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|---|
| nominal | 40 mm | independent | yes / yes | yes / no | no / no | no / no | no / no |
| nominal | 40 mm | size | yes / yes | yes / no | no / no | no / no | no / no |
| nominal | 40 mm | persistent | yes / yes | yes / yes | no / yes | no / yes | no / no |
| nominal | 0 mm | independent | yes / yes | yes / no | no / no | no / no | no / no |
| nominal | 0 mm | size | yes / yes | yes / yes | no / no | no / no | no / no |
| nominal | 0 mm | persistent | yes / yes | yes / yes | no / yes | no / no | no / no |
| both | 40 mm | independent | no / no | no / no | no / no | no / no | no / no |
| both | 40 mm | size | no / no | no / no | no / no | no / no | no / no |
| both | 40 mm | persistent | no / no | no / no | no / no | no / no | no / no |
| both | 0 mm | independent | no / no | no / no | no / no | no / no | no / no |
| both | 0 mm | size | no / no | no / no | no / no | no / no | no / no |
| both | 0 mm | persistent | no / no | no / no | no / no | no / no | no / no |

