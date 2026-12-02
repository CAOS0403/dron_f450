# Campaign B6 — does the contact window lower the touchdown relative speed?

Results package (same structure as `dron_paper_B5` / `dron_paper_B5v2`). Everything is read from the logs by
`scripts/paquete_b6.py`. Repository: branch `alberto/campana-b6` (from `alberto/campana-b5v2`), folder `simulacion/`.
The campaign ran on commit `e7800ce0ffb2a19cfe163f8ef9890a4fe0d670fc`. That commit also fixes the protocol
(`data/campana_B6_protocolo.md`), which was committed before the first counted run. `data/stats.json` records the
commit that built this package.

## 1. What was run and why

The paper's contribution is the contact window (`--sync-modo tiempo_real`), already demonstrated in flight. B6 is
supporting evidence, not a requirement. It asks whether the window also lowers the touchdown relative speed
compared with not using it. Any result is valid and is reported as is.

**Condition (single, "as flown").**
- Platform: random 0.2–0.5 Hz per cycle with a **10 cm** peak-to-peak stroke (`--perfil azar --amp 0.05`; Gazebo
  ground truth: 10.0 cm), plus the X-Y zigzag.
- Control: the flown control code (real-time layer, ring pad) with the B5 realism models and every disturbance
  active. Height comes from the EKF `vz`, and the platform frequency is unknown to the controller.

**Vertical response calibration (`data/campana_B6_calibracion.md`).** A new option, `--retardo-vz-extra`, adds a
thrust delay on top of the B5 realism model. With it at 0, Gazebo already matches flight: command→velocity delay
T = 0.30 s (flight 0.30 s) and τ = 0.31 s (flight 0.33 s). The pre-registered rule therefore selected 0. The
gain K is 1.09 in Gazebo against 1.25 in flight; a delay cannot correct it, and it was left as is.

**Arms** (the same 20 realism seeds, 7001–7020, in every arm; interleaved A1, B1, C1, A2, …):

| Arm | Options | What is removed |
|---|---|---|
| A | `--sync-modo tiempo_real` | nothing (full window) |
| B | A + `--rt-retardo-z 0 --rt-tau-z 0.02` | the drone vertical-delay model inside the prediction |
| C | A + `--rt-v-contacto 5 --rt-v-contacto-max 5` | the velocity gate (the window never blocks on predicted v_rel) |

Date: 1 Dec 2026, 17:16–18:18. Gazebo + SITL were relaunched every 15 runs. There were no environment failures
and no repeated runs: 60 attempts gave 60 results.

Success: true touchdown error ≤ 10 cm, true |v_rel| ≤ 0.6 m/s, t ≤ 90 s, pose ≥ 20 Hz; 95 % Wilson intervals.

## 2. Results by arm (`tabla_B6.tex`, `data/b6_summary.csv`)

| Arm | Success | 95 % CI | \|v_rel\| median / p90 [m/s] | \|v_rel\| > 0.35 | e_xy median / p90 [cm] | Wait at h_commit median / p90 [s] | Aborts per run | t median [s] |
|---|---|---|---|---|---|---|---|---|
| A: full window | 19/20 | 76–99 % | 0.25 / 0.36 | 3/20 | 5.8 / 8.8 | 0.0 / 0.8 | 1.0 | 11.6 |
| B: no drone-delay model | 16/20 | 58–92 % | 0.30 / 0.47 | 9/20 | 5.5 / 10.1 | 0.1 / 0.9 | 1.1 | 9.8 |
| C: no velocity gate | 17/20 | 64–95 % | 0.33 / 0.42 | 6/20 | 6.4 / 9.8 | 0.1 / 0.5 | 1.1 | 9.4 |

All 60 runs touched down; there were no hand-backs and no time-outs.

## 3. Paired tests (`tabla_pareada.tex`, `data/pareado_b6.csv`)

| Comparison | Pairs | HL difference in \|v_rel\| (95 % CI) | Rank-biserial r | First lower / second lower | Wilcoxon p (Holm) | Success 2×2 (both / only A / only other / neither) | Δ success (95 % CI) | McNemar p |
|---|---|---|---|---|---|---|---|---|
| A vs C (velocity gate) | 20 | −0.066 m/s (−0.092 to −0.022) | −0.67 | 17 / 3 | **0.007** (0.029) | 17 / 2 / 0 / 1 | +10 pp (−6 to +29) | 0.50 |
| A vs B (delay model) | 20 | −0.055 m/s (−0.138 to +0.021) | −0.35 | 11 / 9 | 0.17 (0.52) | 16 / 3 / 0 / 1 | +15 pp (−2 to +35) | 0.25 |

- **The primary test (A vs C) is significant.** Removing the velocity gate raises the touchdown speed: the median
  goes from 0.25 to 0.33 m/s, and the speed is higher in 17 of 20 pairs. The gate costs little time: the median
  wait at the commit height is 0.0 s, and the landing time is 11.6 s against 9.4 s.
- **A vs B is not significant.** Without the delay model, the prediction underestimates the contact speed: the
  median predicted is −0.25 m/s and the median actual is −0.31 m/s. Touchdowns above 0.35 m/s rise from 3 to 9 of
  20, but the paired difference is not significant. With 20 pairs this does not rule out an effect; the CI includes
  differences up to −0.14 m/s.
- **Success.** No comparison is significant. The CIs of the success differences are wide (−6 to +29 pp and
  −2 to +35 pp), so these do not show that there is no effect either.

## 4. Prediction quality in arm A (`figures/fig_b6_predicted_vs_actual`)

At the last commit, `rt_v_rel_prev` against the ground-truth v_rel at touchdown (n = 20): bias +0.011 m/s, RMS
0.078 m/s, correlation −0.02. The prediction is accurate on average but does not rank individual runs. The
gate only admits predictions between −0.35 and −0.12 m/s, a narrow range compared with the ±0.08 m/s error.

## 5. Failures and probable cause

| Arm, seed | Failure | Probable cause |
|---|---|---|
| A 7014, C 7014, B 7007, B 7008, B 7012, C 7019 | e_xy 10.0–14.9 cm | lateral drift during the commit, as in B5 (seed 7014 fails this way in both A and C) |
| C 7013 | \|v_rel\| 0.94 m/s | Gazebo contact transient: the drone had already been detected as resting on the pad (EKF vz −0.06 m/s), and the ground truth at the contact instant records a bounce |
| B 7014 | \|v_rel\| 0.67 m/s | same: the recorded pad speed is −0.49 m/s, impossible for the commanded profile (at most 2π·0.5·0.05 ≈ 0.16 m/s) |

Both |v_rel| failures count as failures, as the protocol requires. A post-hoc check, not pre-registered: without
seeds 7013 and 7014, A vs C gives p = 0.018 (18 pairs) and A vs B gives p = 0.13.

## 6. Limitations

- Runs are paired by realism seed; the platform phase at activation is not controlled.
- The Gazebo vertical gain (1.09) is lower than in flight (1.25). A drone that over-responds, as the real one
  does, could make the delay model (arm B) matter more; B6 does not test this.
- Small-wave regime (10 cm stroke, pad |vz| ≤ 0.16 m/s): the result applies to this regime.

## 7. Paragraph for the paper

> In a paired simulation campaign (Gazebo + ArduPilot SITL with the flight-calibrated F450 models: realistic
> telemetry, detection losses, attitude disturbance and a vertical response matched to flight, T = 0.30 s,
> τ = 0.31 s), we compared the full contact window against two ablations on a random 0.2–0.5 Hz, 10 cm platform
> with X-Y zigzag, using the same 20 realism seeds per arm (60 landings, interleaved, protocol fixed before
> running). Removing the velocity gate raised the touchdown relative speed: median |v_rel| 0.33 vs. 0.25 m/s with
> the window (Hodges–Lehmann difference −0.066 m/s, 95 % CI −0.092 to −0.022; paired Wilcoxon p = 0.007, 0.029
> after Holm correction over four tests; lower in 17 of 20 pairs). This came at little cost in time: median wait
> at the commit height 0.0 s, landing time 11.6 vs. 9.4 s. Removing the drone-delay model from the prediction
> shifted the distribution in the same direction (median 0.30 m/s; 9 vs. 3 of 20 touchdowns above 0.35 m/s), but
> the paired difference was not significant (p = 0.17, 95 % CI −0.138 to 0.021). Success rates did not differ
> significantly (19/20, 16/20 and 17/20; McNemar p ≥ 0.25). With 20 pairs per comparison, these non-significant
> results do not rule out an effect. In the full window, the predicted relative speed at the last commit had a
> bias of +0.011 m/s and an RMS error of 0.078 m/s against ground truth.

## 8. Contents

- `tabla_B6.tex`, `tabla_pareada.tex`: LaTeX tables (booktabs).
- `figures/fig_b6_vrel.{png,pdf}`: |v_rel| by arm with paired seeds joined and the 0.35 m/s line;
  `figures/fig_b6_predicted_vs_actual.{png,pdf}`: predicted vs. actual v_rel in arm A.
- `data/b6_runs.csv` (one row per run), `data/b6_summary.csv`, `data/pareado_b6.csv`, `data/stats.json`,
  `data/campana_B6_protocolo.md`, `data/campana_B6_calibracion.md`.
- `scripts/`: the campaign, calibration and analysis scripts and the control/realism layers used.
- `data/logs_B6.tar.gz` (5.8 MB; SHA-256 `a1ff4017f28c1217fa5d427a39bef8afbe05e65120e4cf3d39075afee5d9e00f`): the raw
  logs, which are not versioned in the repository (`logs/` is ignored). `B6/{A,B,C}` holds the 60 campaign runs:
  per-cycle CSVs at 50 Hz with the pad Kalman state `rt_kf_*` and the Gazebo ground truth `gt_*`, plus
  `resumen.csv`, the controller output of each attempt (`intento_*.txt`) and the Gazebo/SITL/oscillator logs. It
  also holds `B6_calib/x{0.00,0.03,0.06}` (18 calibration runs) and `B6_humo/` (3 smoke runs, not counted).
  Extract with `tar -xzf logs_B6.tar.gz`; to regenerate the package, put the folders under `simulacion/logs/` and
  run `scripts/paquete_b6.py --paquete <folder>`.
