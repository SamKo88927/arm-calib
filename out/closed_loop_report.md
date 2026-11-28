## Closed-loop final approach (`arm_calib.closed_loop`)

Seeds 20-39; per (seed, σ) 20 targets (held-out look poses x 2), each run under every servo error model; failed calibrations: 0; targets that left the image at the look pose (dropped from every row): 3. Stop tolerance 0.5 mm, up to 3 looks. Final tool-centre point vs. true target, 3D, mm: median / p95 [95 % bootstrap interval of the p95 over seeds] (simulation).

### nominal arm, standard calibration, stand-off h = 40 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.13 / 2.51 [2.4–2.7] | 2.14 / 5.08 [4.5–5.2] | 3.02 / 7.20 [6.8–7.6] | 4.90 / 12.71 [11.0–13.4] | 6.59 / 17.13 [14.9–18.0] |
| independent | open loop, target from mean of 16 | 0.96 / 2.22 [2.0–2.4] | 1.60 / 3.89 [3.5–4.2] | 2.56 / 5.48 [5.0–5.9] | 4.10 / 8.79 [7.9–10.2] | 5.23 / 12.05 [11.2–12.9] |
| independent | one-shot re-localisation (PnP) | 0.67 / 1.33 [1.2–1.4] | 1.09 / 2.16 [2.1–2.2] | 1.60 / 3.04 [2.9–3.2] | 2.51 / 5.11 [4.7–5.4] | 3.44 / 7.05 [6.5–7.6] |
| independent | closed loop, 1 look | 0.87 / 1.76 [1.6–1.9] | 1.54 / 3.13 [2.8–3.4] | 2.14 / 4.32 [4.1–4.5] | 3.45 / 7.02 [6.6–7.8] | 5.00 / 10.35 [9.2–10.9] |
| independent | closed loop, 2 looks | 0.85 / 1.60 [1.5–1.8] | 1.45 / 3.02 [2.8–3.4] | 2.15 / 4.14 [3.9–4.4] | 3.56 / 6.91 [6.4–7.5] | 4.79 / 9.60 [9.0–10.5] |
| independent | closed loop, 3 looks | 0.84 / 1.72 [1.5–1.9] | 1.45 / 2.97 [2.8–3.1] | 2.11 / 4.24 [3.9–4.7] | 3.50 / 6.75 [6.5–7.6] | 4.86 / 9.81 [8.8–10.4] |
| size | open loop, target from 1 reading | 1.08 / 2.54 [2.4–2.7] | 2.12 / 5.18 [4.6–5.6] | 3.01 / 7.20 [6.5–8.0] | 4.85 / 10.67 [9.9–11.4] | 7.22 / 16.73 [14.9–21.3] |
| size | open loop, target from mean of 16 | 0.93 / 2.13 [1.9–2.3] | 1.63 / 3.71 [3.4–4.2] | 2.37 / 5.39 [5.2–6.0] | 4.07 / 9.21 [8.9–10.1] | 5.70 / 12.94 [11.9–14.6] |
| size | one-shot re-localisation (PnP) | 0.67 / 1.43 [1.3–1.5] | 1.06 / 2.15 [2.0–2.3] | 1.56 / 3.14 [3.0–3.5] | 2.59 / 5.13 [4.7–5.5] | 3.73 / 6.96 [6.6–7.6] |
| size | closed loop, 1 look | 0.76 / 1.53 [1.5–1.7] | 1.32 / 2.73 [2.6–2.9] | 1.84 / 3.94 [3.7–4.3] | 3.07 / 7.08 [6.2–7.4] | 4.23 / 9.51 [9.0–10.3] |
| size | closed loop, 2 looks | 0.78 / 1.73 [1.5–1.9] | 1.21 / 2.78 [2.7–3.0] | 1.83 / 4.02 [3.8–4.2] | 2.65 / 6.27 [5.7–6.9] | 4.23 / 9.61 [8.4–10.1] |
| size | closed loop, 3 looks | 0.73 / 1.54 [1.4–1.6] | 1.25 / 2.75 [2.5–3.1] | 1.77 / 3.81 [3.5–4.1] | 3.04 / 7.12 [6.4–7.5] | 4.28 / 9.72 [8.5–10.3] |
| persistent | open loop, target from 1 reading | 0.92 / 2.03 [1.8–2.3] | 1.63 / 3.71 [3.4–4.0] | 2.37 / 5.64 [5.1–6.3] | 3.50 / 9.06 [8.6–9.8] | 5.25 / 12.85 [11.1–14.3] |
| persistent | open loop, target from mean of 16 | 0.69 / 1.29 [1.2–1.5] | 0.97 / 2.21 [2.0–2.4] | 1.34 / 2.90 [2.7–3.4] | 2.10 / 5.28 [5.1–5.7] | 3.06 / 6.72 [6.1–7.1] |
| persistent | one-shot re-localisation (PnP) | 0.73 / 1.44 [1.3–1.6] | 1.09 / 2.36 [2.2–2.5] | 1.64 / 3.14 [2.9–3.5] | 2.49 / 5.27 [4.9–5.9] | 3.71 / 6.48 [6.0–6.9] |
| persistent | closed loop, 1 look | 0.62 / 1.18 [1.1–1.2] | 0.64 / 1.17 [1.1–1.3] | 0.63 / 1.19 [1.1–1.2] | 0.68 / 1.25 [1.2–1.3] | 0.73 / 1.45 [1.4–1.5] |
| persistent | closed loop, 2 looks | 0.61 / 1.12 [1.1–1.2] | 0.60 / 1.22 [1.2–1.3] | 0.61 / 1.18 [1.1–1.2] | 0.66 / 1.29 [1.2–1.3] | 0.74 / 1.40 [1.3–1.5] |
| persistent | closed loop, 3 looks | 0.60 / 1.14 [1.1–1.3] | 0.60 / 1.12 [1.0–1.2] | 0.58 / 1.14 [1.1–1.2] | 0.66 / 1.22 [1.1–1.3] | 0.72 / 1.43 [1.3–1.6] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.28 looks, 0.0 % failed, σ 0.2° 2.80 looks, 0.0 % failed, σ 0.3° 2.92 looks, 0.0 % failed, σ 0.5° 2.99 looks, 0.0 % failed, σ 0.7° 3.00 looks, 0.0 % failed; size: σ 0.1° 2.14 looks, 0.0 % failed, σ 0.2° 2.61 looks, 0.0 % failed, σ 0.3° 2.83 looks, 0.0 % failed, σ 0.5° 2.96 looks, 0.0 % failed, σ 0.7° 2.99 looks, 0.0 % failed; persistent: σ 0.1° 2.15 looks, 0.0 % failed, σ 0.2° 2.42 looks, 0.0 % failed, σ 0.3° 2.48 looks, 0.0 % failed, σ 0.5° 2.56 looks, 0.0 % failed, σ 0.7° 2.57 looks, 0.0 % failed.

### nominal arm, standard calibration, stand-off h = 0 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.08 / 2.54 [2.4–2.7] | 2.20 / 5.00 [4.7–5.5] | 3.04 / 7.31 [6.8–8.1] | 4.79 / 13.23 [12.2–13.7] | 6.83 / 18.50 [16.7–19.3] |
| independent | open loop, target from mean of 16 | 0.90 / 2.08 [1.9–2.4] | 1.77 / 3.97 [3.8–4.0] | 2.47 / 5.50 [5.2–5.9] | 3.95 / 9.69 [9.0–10.2] | 5.72 / 12.27 [11.2–13.3] |
| independent | one-shot re-localisation (PnP) | 0.65 / 1.31 [1.2–1.3] | 1.08 / 2.39 [2.1–2.6] | 1.55 / 3.35 [3.1–3.5] | 2.54 / 5.06 [4.8–5.4] | 3.65 / 7.29 [7.0–7.6] |
| independent | closed loop, 1 look | 0.71 / 1.60 [1.5–1.7] | 1.38 / 3.05 [2.7–3.2] | 1.97 / 4.57 [4.0–4.7] | 3.34 / 7.56 [7.0–7.8] | 4.53 / 9.86 [8.7–11.1] |
| independent | closed loop, 2 looks | 0.64 / 1.60 [1.5–1.8] | 1.27 / 2.78 [2.6–3.0] | 2.04 / 4.43 [3.9–4.7] | 3.56 / 7.27 [6.7–7.7] | 4.57 / 10.04 [9.5–10.7] |
| independent | closed loop, 3 looks | 0.56 / 1.46 [1.3–1.5] | 1.28 / 2.82 [2.6–3.0] | 2.03 / 4.30 [4.1–4.8] | 3.37 / 7.29 [6.5–8.1] | 4.62 / 9.65 [9.0–10.2] |
| size | open loop, target from 1 reading | 1.06 / 2.47 [2.4–2.8] | 2.02 / 4.68 [4.5–4.9] | 3.01 / 7.17 [6.6–7.6] | 4.64 / 12.05 [11.0–12.5] | 7.03 / 16.29 [15.0–17.6] |
| size | open loop, target from mean of 16 | 0.91 / 2.04 [1.9–2.2] | 1.68 / 3.57 [3.3–3.8] | 2.38 / 5.49 [5.0–6.3] | 4.07 / 9.23 [8.8–9.8] | 5.82 / 13.14 [12.1–14.3] |
| size | one-shot re-localisation (PnP) | 0.63 / 1.24 [1.1–1.4] | 1.07 / 2.10 [1.9–2.3] | 1.57 / 3.05 [2.9–3.2] | 2.62 / 5.24 [5.0–5.5] | 3.64 / 7.05 [6.7–7.8] |
| size | closed loop, 1 look | 0.55 / 1.12 [1.1–1.2] | 0.80 / 2.06 [1.9–2.2] | 1.17 / 2.73 [2.6–3.1] | 2.19 / 5.06 [4.8–5.9] | 3.33 / 7.70 [7.2–8.5] |
| size | closed loop, 2 looks | 0.48 / 1.18 [1.1–1.2] | 0.67 / 1.66 [1.5–1.8] | 1.03 / 2.59 [2.3–3.0] | 1.95 / 4.55 [4.1–5.0] | 3.10 / 6.94 [6.1–7.6] |
| size | closed loop, 3 looks | 0.43 / 1.00 [0.9–1.1] | 0.58 / 1.55 [1.4–1.8] | 0.94 / 2.58 [2.2–2.7] | 1.78 / 4.96 [4.3–5.5] | 2.92 / 6.93 [6.6–7.7] |
| persistent | open loop, target from 1 reading | 0.90 / 1.93 [1.9–2.1] | 1.62 / 3.67 [3.4–4.0] | 2.26 / 5.37 [5.0–5.7] | 3.54 / 9.34 [8.7–9.6] | 5.23 / 12.87 [11.4–14.7] |
| persistent | open loop, target from mean of 16 | 0.65 / 1.32 [1.3–1.4] | 0.95 / 2.26 [2.1–2.4] | 1.35 / 2.95 [2.7–3.2] | 2.04 / 5.49 [4.8–5.8] | 3.05 / 6.58 [6.3–7.4] |
| persistent | one-shot re-localisation (PnP) | 0.68 / 1.29 [1.2–1.4] | 1.13 / 2.28 [2.2–2.5] | 1.60 / 3.06 [2.8–3.3] | 2.53 / 5.28 [4.8–5.6] | 3.67 / 6.75 [6.2–7.2] |
| persistent | closed loop, 1 look | 0.52 / 1.07 [1.0–1.2] | 0.60 / 1.42 [1.1–1.9] | 0.58 / 2.30 [1.4–2.9] | 0.65 / 3.20 [1.8–3.9] | 0.73 / 4.69 [1.8–5.5] |
| persistent | closed loop, 2 looks | 0.47 / 1.10 [1.0–1.2] | 0.55 / 1.37 [1.1–1.7] | 0.52 / 2.30 [1.3–3.0] | 0.54 / 3.20 [1.8–3.9] | 0.64 / 4.69 [1.7–5.5] |
| persistent | closed loop, 3 looks | 0.44 / 1.02 [0.8–1.1] | 0.49 / 1.37 [1.1–1.7] | 0.47 / 2.30 [1.6–2.9] | 0.47 / 3.20 [1.6–3.9] | 0.59 / 4.69 [1.7–5.5] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.48 looks, 18.4 % failed, σ 0.2° 2.82 looks, 15.4 % failed, σ 0.3° 2.92 looks, 15.7 % failed, σ 0.5° 3.00 looks, 16.2 % failed, σ 0.7° 3.00 looks, 17.1 % failed; size: σ 0.1° 2.27 looks, 19.9 % failed, σ 0.2° 2.69 looks, 15.6 % failed, σ 0.3° 2.87 looks, 15.5 % failed, σ 0.5° 2.96 looks, 15.9 % failed, σ 0.7° 2.99 looks, 16.9 % failed; persistent: σ 0.1° 2.31 looks, 21.1 % failed, σ 0.2° 2.55 looks, 16.9 % failed, σ 0.3° 2.54 looks, 18.5 % failed, σ 0.5° 2.62 looks, 18.1 % failed, σ 0.7° 2.68 looks, 17.0 % failed.

### ±2° zero offsets and ±1 mm link errors, calibration with offset and link estimation, stand-off h = 40 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.44 / 2.83 [2.5–3.1] | 2.22 / 4.51 [4.3–5.1] | 3.05 / 6.77 [6.5–7.5] | 4.89 / 11.23 [10.1–12.0] | 6.91 / 16.73 [15.1–17.6] |
| independent | open loop, target from mean of 16 | 1.27 / 2.65 [2.2–3.0] | 1.97 / 3.98 [3.5–4.4] | 2.68 / 5.73 [5.4–6.2] | 3.77 / 9.43 [9.1–9.9] | 5.71 / 13.22 [11.9–14.4] |
| independent | one-shot re-localisation (PnP) | 1.05 / 2.29 [1.9–2.4] | 1.51 / 3.36 [2.6–4.1] | 1.81 / 3.45 [3.2–3.6] | 2.78 / 5.55 [5.2–5.9] | 3.84 / 7.87 [7.5–8.1] |
| independent | closed loop, 1 look | 1.21 / 2.32 [2.0–2.5] | 1.74 / 3.72 [3.1–4.3] | 2.30 / 4.50 [4.2–4.8] | 3.59 / 7.18 [6.5–7.8] | 5.04 / 9.36 [8.8–10.1] |
| independent | closed loop, 2 looks | 1.24 / 2.35 [2.0–2.5] | 1.72 / 3.62 [3.1–4.1] | 2.34 / 4.21 [3.9–4.6] | 3.72 / 7.11 [6.6–7.4] | 5.32 / 9.97 [9.1–10.5] |
| independent | closed loop, 3 looks | 1.10 / 2.46 [2.0–2.7] | 1.82 / 3.63 [3.2–4.0] | 2.32 / 4.30 [4.2–4.6] | 3.70 / 7.22 [6.9–7.7] | 4.99 / 10.06 [9.5–11.4] |
| size | open loop, target from 1 reading | 1.35 / 3.02 [2.6–3.2] | 2.26 / 5.02 [4.5–5.4] | 3.21 / 7.09 [6.4–7.5] | 5.11 / 11.86 [10.4–12.8] | 7.20 / 17.08 [14.8–19.5] |
| size | open loop, target from mean of 16 | 1.23 / 2.64 [2.4–2.9] | 2.05 / 4.01 [3.6–4.3] | 2.65 / 5.62 [5.4–6.0] | 4.04 / 8.99 [8.0–9.6] | 5.71 / 13.15 [11.7–15.3] |
| size | one-shot re-localisation (PnP) | 1.00 / 2.28 [1.7–2.4] | 1.43 / 3.22 [2.6–3.9] | 1.79 / 3.44 [3.2–3.8] | 2.84 / 6.08 [5.4–6.6] | 4.00 / 7.87 [7.4–8.5] |
| size | closed loop, 1 look | 1.05 / 2.39 [2.0–2.5] | 1.68 / 3.52 [3.0–4.1] | 2.15 / 4.64 [4.3–4.8] | 3.22 / 7.32 [6.6–8.0] | 4.82 / 9.23 [8.8–9.6] |
| size | closed loop, 2 looks | 1.06 / 2.27 [1.9–2.4] | 1.51 / 3.47 [2.7–4.0] | 2.00 / 4.22 [3.9–4.4] | 3.10 / 6.78 [6.2–7.3] | 4.30 / 8.97 [8.3–9.5] |
| size | closed loop, 3 looks | 1.03 / 2.36 [2.0–2.6] | 1.64 / 3.37 [2.8–3.8] | 1.97 / 4.01 [3.8–4.6] | 3.12 / 6.82 [6.2–7.1] | 4.17 / 9.33 [8.4–10.2] |
| persistent | open loop, target from 1 reading | 1.22 / 2.56 [2.3–2.8] | 1.88 / 4.48 [3.8–4.9] | 2.48 / 5.60 [5.0–6.0] | 3.73 / 8.95 [8.3–9.4] | 5.25 / 11.48 [10.5–13.0] |
| persistent | open loop, target from mean of 16 | 0.94 / 2.31 [1.8–2.5] | 1.27 / 3.09 [2.4–3.9] | 1.61 / 3.64 [3.2–3.9] | 2.05 / 5.55 [4.9–5.9] | 3.05 / 7.25 [6.6–8.2] |
| persistent | one-shot re-localisation (PnP) | 1.01 / 2.29 [1.8–2.5] | 1.42 / 3.08 [2.5–3.6] | 1.80 / 3.65 [3.3–3.8] | 2.67 / 5.35 [5.1–5.8] | 3.70 / 7.85 [7.4–8.1] |
| persistent | closed loop, 1 look | 0.90 / 2.19 [1.6–2.4] | 0.93 / 2.90 [1.6–3.3] | 0.97 / 2.05 [1.7–2.3] | 1.03 / 2.00 [1.6–2.2] | 1.15 / 2.70 [2.1–3.0] |
| persistent | closed loop, 2 looks | 0.87 / 2.16 [1.6–2.3] | 0.96 / 2.92 [1.6–3.2] | 0.94 / 2.09 [1.7–2.3] | 0.96 / 1.91 [1.6–2.1] | 1.13 / 2.65 [2.2–3.1] |
| persistent | closed loop, 3 looks | 0.80 / 2.06 [1.5–2.2] | 0.92 / 2.89 [1.7–3.1] | 0.99 / 1.96 [1.6–2.3] | 0.97 / 1.91 [1.6–2.1] | 1.15 / 2.68 [2.1–2.9] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.45 looks, 0.0 % failed, σ 0.2° 2.81 looks, 0.0 % failed, σ 0.3° 2.92 looks, 0.0 % failed, σ 0.5° 2.97 looks, 0.0 % failed, σ 0.7° 2.99 looks, 0.0 % failed; size: σ 0.1° 2.24 looks, 0.0 % failed, σ 0.2° 2.69 looks, 0.0 % failed, σ 0.3° 2.85 looks, 0.0 % failed, σ 0.5° 2.97 looks, 0.0 % failed, σ 0.7° 2.99 looks, 0.0 % failed; persistent: σ 0.1° 2.20 looks, 0.0 % failed, σ 0.2° 2.40 looks, 0.0 % failed, σ 0.3° 2.50 looks, 0.0 % failed, σ 0.5° 2.56 looks, 0.0 % failed, σ 0.7° 2.58 looks, 0.0 % failed.

### ±2° zero offsets and ±1 mm link errors, calibration with offset and link estimation, stand-off h = 0 mm

| servo error model | method | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|
| independent | open loop, target from 1 reading | 1.47 / 2.94 [2.7–3.2] | 2.33 / 4.86 [4.3–5.3] | 3.03 / 7.17 [6.4–8.1] | 5.07 / 11.07 [10.5–11.9] | 7.01 / 15.28 [13.6–17.2] |
| independent | open loop, target from mean of 16 | 1.33 / 2.60 [2.3–2.8] | 2.04 / 4.09 [3.7–4.3] | 2.60 / 5.72 [5.4–6.2] | 4.13 / 9.30 [8.2–10.5] | 5.61 / 12.91 [11.8–13.4] |
| independent | one-shot re-localisation (PnP) | 1.03 / 2.22 [1.7–2.6] | 1.46 / 3.42 [2.6–3.7] | 1.83 / 3.53 [3.2–3.8] | 2.74 / 5.50 [4.8–5.9] | 3.87 / 7.26 [7.1–8.1] |
| independent | closed loop, 1 look | 1.11 / 2.48 [2.0–2.6] | 1.75 / 3.79 [3.1–4.6] | 2.18 / 4.70 [4.1–4.8] | 3.51 / 6.90 [6.4–7.9] | 4.84 / 9.89 [9.0–11.1] |
| independent | closed loop, 2 looks | 1.04 / 2.36 [2.0–2.5] | 1.76 / 3.68 [3.1–4.4] | 2.26 / 4.41 [4.2–4.6] | 3.54 / 7.27 [6.7–8.0] | 5.05 / 10.04 [9.5–11.1] |
| independent | closed loop, 3 looks | 0.99 / 2.36 [2.0–2.7] | 1.72 / 3.82 [3.2–4.5] | 2.16 / 4.25 [4.0–4.6] | 3.52 / 7.34 [6.7–7.9] | 4.99 / 9.98 [9.0–11.0] |
| size | open loop, target from 1 reading | 1.37 / 2.84 [2.5–3.0] | 2.35 / 5.00 [4.5–5.3] | 3.15 / 7.50 [6.8–8.4] | 4.77 / 11.79 [10.5–12.8] | 6.82 / 17.57 [15.5–19.5] |
| size | open loop, target from mean of 16 | 1.24 / 2.54 [2.2–2.9] | 1.95 / 4.22 [3.8–4.8] | 2.69 / 5.96 [5.4–6.2] | 3.97 / 8.96 [8.1–9.9] | 5.68 / 13.33 [11.9–14.7] |
| size | one-shot re-localisation (PnP) | 1.01 / 2.23 [1.8–2.5] | 1.49 / 3.08 [2.4–4.1] | 1.87 / 3.57 [3.4–3.7] | 2.79 / 5.63 [5.2–5.9] | 3.95 / 7.71 [6.8–8.5] |
| size | closed loop, 1 look | 0.94 / 2.20 [1.7–2.5] | 1.22 / 3.22 [2.2–4.0] | 1.62 / 3.31 [3.1–3.7] | 2.33 / 5.00 [4.5–5.8] | 3.81 / 8.53 [7.5–9.1] |
| size | closed loop, 2 looks | 0.85 / 2.16 [1.5–2.4] | 1.10 / 3.18 [2.0–3.7] | 1.46 / 3.19 [2.8–3.5] | 2.20 / 4.88 [4.4–5.2] | 3.21 / 6.83 [6.3–7.4] |
| size | closed loop, 3 looks | 0.81 / 2.08 [1.6–2.4] | 1.03 / 3.08 [1.8–3.7] | 1.36 / 3.01 [2.5–3.6] | 2.05 / 4.87 [4.4–5.7] | 3.23 / 6.89 [6.3–7.7] |
| persistent | open loop, target from 1 reading | 1.25 / 2.55 [2.2–2.7] | 1.84 / 4.34 [3.8–4.8] | 2.44 / 5.58 [5.2–6.1] | 3.70 / 9.17 [8.1–9.6] | 5.20 / 11.61 [10.7–13.4] |
| persistent | open loop, target from mean of 16 | 0.99 / 2.23 [1.8–2.4] | 1.23 / 3.21 [2.4–3.7] | 1.67 / 3.55 [3.3–3.7] | 2.05 / 5.14 [4.8–5.7] | 3.03 / 7.12 [6.6–8.0] |
| persistent | one-shot re-localisation (PnP) | 1.03 / 2.30 [1.8–2.4] | 1.37 / 3.16 [2.5–3.7] | 1.80 / 3.63 [3.1–3.8] | 2.72 / 5.56 [5.4–5.8] | 3.72 / 7.81 [7.4–8.5] |
| persistent | closed loop, 1 look | 0.88 / 2.16 [1.7–2.3] | 0.98 / 3.12 [1.7–3.8] | 1.05 / 2.27 [1.9–2.6] | 1.01 / 2.82 [2.0–3.7] | 1.23 / 4.14 [2.9–5.4] |
| persistent | closed loop, 2 looks | 0.88 / 2.06 [1.5–2.3] | 0.95 / 3.06 [1.6–3.6] | 0.99 / 2.29 [1.8–2.6] | 0.96 / 2.82 [2.0–3.9] | 1.17 / 4.14 [2.9–5.4] |
| persistent | closed loop, 3 looks | 0.84 / 2.07 [1.6–2.2] | 0.89 / 3.04 [1.6–3.7] | 0.95 / 2.22 [1.7–2.5] | 0.94 / 2.82 [1.9–3.7] | 1.18 / 4.14 [2.8–5.4] |

n per cell: 400, 400, 400, 400, 400. Initial PnP failures (target dropped from the PnP rows): 0. Looks used and PnP failures per look (failure = no correction at that look): independent: σ 0.1° 2.54 looks, 14.3 % failed, σ 0.2° 2.89 looks, 15.1 % failed, σ 0.3° 2.95 looks, 14.1 % failed, σ 0.5° 2.98 looks, 15.0 % failed, σ 0.7° 2.99 looks, 15.2 % failed; size: σ 0.1° 2.44 looks, 13.9 % failed, σ 0.2° 2.75 looks, 14.6 % failed, σ 0.3° 2.91 looks, 13.7 % failed, σ 0.5° 2.97 looks, 13.9 % failed, σ 0.7° 2.99 looks, 14.4 % failed; persistent: σ 0.1° 2.37 looks, 14.3 % failed, σ 0.2° 2.52 looks, 15.3 % failed, σ 0.3° 2.58 looks, 16.7 % failed, σ 0.5° 2.65 looks, 14.1 % failed, σ 0.7° 2.66 looks, 16.4 % failed.

### Where p95 < 3 mm is reached (upper end of the 95 % interval < 3 mm), one-shot / closed loop (3 looks)

| truth | stand-off | servo error model | σ 0.1° | σ 0.2° | σ 0.3° | σ 0.5° | σ 0.7° |
|---|---|---|---|---|---|---|---|
| nominal | 40 mm | independent | yes / yes | yes / no | no / no | no / no | no / no |
| nominal | 40 mm | size | yes / yes | yes / no | no / no | no / no | no / no |
| nominal | 40 mm | persistent | yes / yes | yes / yes | no / yes | no / yes | no / yes |
| nominal | 0 mm | independent | yes / yes | yes / yes | no / no | no / no | no / no |
| nominal | 0 mm | size | yes / yes | yes / yes | no / yes | no / no | no / no |
| nominal | 0 mm | persistent | yes / yes | yes / yes | no / yes | no / no | no / no |
| both | 40 mm | independent | yes / yes | no / no | no / no | no / no | no / no |
| both | 40 mm | size | yes / yes | no / no | no / no | no / no | no / no |
| both | 40 mm | persistent | yes / yes | no / no | no / yes | no / yes | no / yes |
| both | 0 mm | independent | yes / yes | no / no | no / no | no / no | no / no |
| both | 0 mm | size | yes / yes | no / no | no / no | no / no | no / no |
| both | 0 mm | persistent | yes / yes | no / no | no / yes | no / no | no / no |

