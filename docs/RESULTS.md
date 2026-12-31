# Experiment results and interpretation

## Experiment conditions

The principal comparisons used CARLA 0.9.16, synchronous mode, \(dt=0.05\) s, spawn 4, target speeds of 20/25/30 km/h, an 18 s duration, and route ID `d5556c3d5154`. The generated reference route was 191.814 m. The same longitudinal PID settings were retained. Most configurations have one run, so reported differences are descriptive rather than statistical.

The shared error convention is positive-right CTE. `cte_m` is vehicle-centre CTE for comparison; `front_cte_m` is Stanley's controller input. Metrics are copied or summarized in centimetres for readability, while the raw experiment logs use metres.

## Pure Pursuit: lookahead sweep

The 25 km/h values below are from the metrics and raw logs in this repository. The 20 and 30 km/h values are reported from earlier runs on the same route.

| Speed | Lookahead | CTE MAE | CTE RMSE | Max absolute CTE | Heading MAE | Steering total variation |
|---:|---:|---:|---:|---:|---:|---:|
| 20 km/h | 5 m | 5.45 cm | 6.63 cm | 14.50 cm | 1.178° | 0.350 |
| 20 km/h | 6 m | 6.72 cm | 8.27 cm | 19.86 cm | 1.243° | 0.276 |
| 20 km/h | 7 m | 7.98 cm | 9.94 cm | 25.10 cm | 1.318° | 0.247 |
| 25 km/h | 5 m | 5.40 cm | 7.22 cm | 16.15 cm | 0.877° | 0.410 |
| 25 km/h | 6 m | 6.74 cm | 9.06 cm | 21.69 cm | 0.940° | 0.325 |
| 25 km/h | 7 m | 7.98 cm | 10.77 cm | 27.73 cm | 1.012° | 0.287 |
| 30 km/h | 5 m | 5.41 cm | 7.77 cm | 17.34 cm | 0.674° | 0.474 |
| 30 km/h | 6 m | 6.85 cm | 10.00 cm | 24.39 cm | 0.719° | 0.365 |
| 30 km/h | 7 m | 8.39 cm | 11.84 cm | 30.98 cm | 0.810° | 0.337 |

Across the tested range, 5 m had the smallest CTE MAE and RMSE. The 7 m lookahead reduced steering variation but increased path error. At 5 m, first-50-metre CTE MAE rose from 5.96 cm at 20 km/h to 8.81 cm at 30 km/h. This supports 5 m as the accuracy-focused baseline on this route; it does not establish a best setting for other maps or speeds.

## Stanley: gain sweep

These metrics are from the Stanley metrics CSVs. The `first-50 m` column provides the common route-distance comparison window; the full-run columns depend on each run's travelled distance and time history.

| Speed | Gain \(k\) | Full-run CTE MAE | Full-run CTE RMSE | Max absolute CTE | First-50 m CTE MAE | Heading MAE | Peak normalized steer |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 20 km/h | 0.5 | 3.99 cm | 5.12 cm | 10.75 cm | **2.85 cm** | 1.058° | 0.104 |
| 20 km/h | 1.0 | 3.30 cm | 3.97 cm | 9.99 cm | 4.50 cm | 1.003° | 0.104 |
| 20 km/h | 2.0 | 4.77 cm | 5.88 cm | 9.99 cm | 6.61 cm | 0.989° | 0.161 |
| 25 km/h | 0.5 | 9.06 cm | 10.90 cm | 23.38 cm | 8.20 cm | 0.876° | 0.106 |
| 25 km/h | 1.0 | 2.44 cm | 3.55 cm | 9.99 cm | **2.93 cm** | 0.745° | 0.105 |
| 25 km/h | 2.0 | 2.40 cm | 3.38 cm | 9.99 cm | 4.27 cm | 0.727° | 0.161 |
| 30 km/h | 0.5 | 13.07 cm | 16.77 cm | 36.17 cm | 13.67 cm | 0.783° | 0.106 |
| 30 km/h | 1.0 | 5.04 cm | 7.00 cm | 16.64 cm | 6.62 cm | 0.618° | 0.107 |
| 30 km/h | 2.0 | 1.33 cm | 2.57 cm | 9.99 cm | **2.18 cm** | 0.570° | 0.161 |

The gain with the best first-50-metre result changes with speed in these trials: 0.5 at 20 km/h, 1.0 at 25 km/h, and 2.0 at 30 km/h. The 30 km/h \(k=2\) run is the strongest measured Stanley result in the sweep; its performance should not be generalized beyond this path and single run.

## Pure Pursuit vs. Stanley

This compares Pure Pursuit at its lowest-error tested lookahead (5 m) with Stanley at the lowest-error tested gain in each speed group. It is a tuned-configuration comparison, not a same-parameter comparison. The figures use first-50-metre centre-CTE MAE.

| Speed | Pure Pursuit, \(L_d=5\) m | Stanley, selected \(k\) | Stanley first-50 m MAE | Lower measured MAE |
|---:|---:|---:|---:|---|
| 20 km/h | 5.96 cm | 0.5 | 2.85 cm | Stanley |
| 25 km/h | 7.40 cm | 1.0 | 2.93 cm | Stanley |
| 30 km/h | 8.81 cm | 2.0 | 2.18 cm | Stanley |

The Pure Pursuit figures are the reported first-50-metre results; the 25 km/h values were checked against the attached metrics/logs, while 20 and 30 km/h values remain handoff-reported. Stanley figures are taken from its metrics files. The comparison remains preliminary because each configuration was run once. Both use vehicle-centre CTE according to the project notes; Stanley's front-axle error is a separate controller input.

## Stanley: lateral-offset robustness

Requested offset is a displacement from the default spawn, not an absolute target CTE. The default centre CTE is approximately \(-0.1\) m, so the test pairs are asymmetric in actual path-relative starting CTE. All rows used \(k=1\), 30 km/h, 18 s, the same route and the default 0.35 steering cap. Actual initial CTE and recovery values below are computed from the uploaded logs. Recovery time is the first sample with \(|CTE|\le0.1\) m; it does not mean the threshold remained satisfied.

| Requested offset | Direction | Initial centre CTE | CTE MAE | Maximum \(|CTE|\) | First \(|CTE|\le0.1\) m | Stop / collision |
|---:|---|---:|---:|---:|---:|---|
| 0.3 m | negative | -0.400 m | 8.12 cm | 0.400 m | 2.05 s | 18 s / no collision |
| 0.3 m | positive | +0.200 m | 5.90 cm | 0.200 m | 1.55 s | 18 s / no collision |
| 0.5 m | negative | -0.600 m | 9.98 cm | 0.600 m | 2.60 s | 18 s / no collision |
| 0.5 m | positive | +0.400 m | 7.75 cm | 0.400 m | 2.40 s | 18 s / no collision |
| 0.75 m | negative | -0.850 m | 12.76 cm | 0.850 m | 3.80 s | 18 s / no collision |
| 0.75 m | positive | +0.650 m | 10.05 cm | 0.650 m | 2.70 s | 18 s / no collision |
| 1.0 m | negative | -1.100 m | 15.18 cm | 1.100 m | 4.25 s | 18 s / no collision |
| 1.0 m | positive | +0.900 m | 12.42 cm | 0.900 m | 2.90 s | 18 s / no collision |
| 2.0 m | negative | -2.100 m | 26.20 cm | 2.100 m | 5.30 s | 18 s / no collision |
| 2.0 m | positive | +1.900 m | 22.85 cm | 1.900 m | 3.55 s | 18 s / no collision |

As requested offset grows, the observed start error and recovery time also grow. Since the initial errors differ in magnitude for each sign, these pairs do not isolate controller left/right asymmetry. The user visually checked that the 2 m-offset simulation remained in-lane; lane-invasion sensor events were not logged.

## Stanley: heading disturbance

Vehicle yaw was rotated while the centre position and route were held fixed. The logged heading error is route yaw minus vehicle yaw, so its initial sign is opposite the requested yaw offset. `front_cte_m` changes with the rotated vehicle orientation even when centre CTE remains near \(-0.1\) m.

| Requested yaw | Cap | Initial heading error | Initial front CTE | Maximum \(|CTE|\) | Steering at cap | Recorded duration | Result |
|---:|---:|---:|---:|---:|---|---:|---|
| +5° | 0.35 | -5° | +0.024 m | 0.339 m | none | 18 s | completed |
| -5° | 0.35 | +5° | -0.224 m | 0.345 m | none | 18 s | completed |
| +30° | 0.35 | -30° | +0.613 m | 0.577 m | 1.00 s | 18 s | completed |
| -30° | 0.35 | +30° | -0.812 m | 0.741 m | 1.05 s | 18 s | completed |
| +45° | 0.35 | -45° | +0.908 m | 1.645 m | 1.45 s | 18 s | completed |
| -45° | 0.35 | +45° | -1.108 m | 1.842 m | 1.50 s | 18 s | completed |
| +50° | 0.35 | -50° | +0.992 m | 2.143 m | 1.60 s | 18 s | completed |
| +55° | 0.35 | -55° | +1.067 m | 2.430 m | 1.50 s | 1.55 s | cross-track cutoff |
| +60° | 0.35 | -60° | +1.134 m | 2.379 m | 1.35 s | 1.40 s | cross-track cutoff |
| +55° | 0.70 | -55° | +1.067 m | 1.020 m | 0.95 s | 18 s | completed |

The ±5° pair has lower initial front-axle CTE than the larger disturbances. The +55° run completed with a 0.70 cap; the otherwise same +55° case with the 0.35 cap hit the 2.5 m safety cutoff. That supports recovery for this tested direction and configuration with the increased cap, but it is not a symmetric cap experiment because no corresponding \(-55°\), 0.70-cap result was provided.

The +60° case is a truncated diagnostic result. Its metrics summary covers only the samples before the cross-track guard stopped the run; do not compare its run-average metrics directly with completed 18-second results.

### Steering-cap trade-off at +55°

| Normalized steering cap | Recorded duration | Maximum logged \(|CTE|\) | Steering at cap | Outcome |
|---:|---:|---:|---:|---|
| 0.35 | 1.55 s | 2.430 m | about 1.50 s | stopped by cross-track guard |
| 0.70 | 18.00 s | 1.020 m | about 0.95 s | completed; no recorded collision |

Increasing the cap allowed this +55° run to finish and recover. This is a single-direction test at each cap, so it shows what happened in these runs; it is not enough to establish a general benefit or safety margin. The cap is a normalized CARLA steering command, not a wheel angle in degrees.

## Low-speed Stanley softening

At each target speed, \(v_0=1\) m/s was compared with \(v_0=0\) m/s. Both variants completed 18 seconds without collisions. The run pair at each speed used identical conditions and route. \(v_0=1\) avoided the initial steering-cap hit seen with \(v_0=0\), while CTE MAE changed only slightly.

| Speed | Softening \(v_0\) | CTE MAE | CTE RMSE | Max \(|CTE|\) | Peak \(|steer|\) | Steering at cap |
|---:|---:|---:|---:|---:|---:|---:|
| 5 km/h | 1 m/s | 7.88 cm | 8.64 cm | 11.89 cm | 0.082 | none |
| 5 km/h | 0 m/s | 7.41 cm | 8.29 cm | 11.52 cm | 0.350 | 0.45 s |
| 8 km/h | 1 m/s | 9.25 cm | 9.81 cm | 13.86 cm | 0.094 | none |
| 8 km/h | 0 m/s | 9.00 cm | 9.64 cm | 13.84 cm | 0.350 | 0.45 s |
| 12 km/h | 1 m/s | 10.34 cm | 10.89 cm | 14.33 cm | 0.102 | none |
| 12 km/h | 0 m/s | 10.32 cm | 10.93 cm | 14.47 cm | 0.350 | 0.45 s |

For this zero-disturbance startup, softening reduced the steering spike without a material CTE change. It should not be interpreted as a general result for disturbed starts or all routes.

## Files, units, and provenance

- `results/pure_pursuit_sweep.csv` — reported historical Pure Pursuit sweep, with uploaded 25 km/h runs verified.
- `results/stanley_gain_sweep.csv` — Stanley gain-sweep metrics.
- `results/controller_comparison_first50m.csv` — selected first-50-metre comparison above.
- `results/stanley_offset_recovery.csv` — uploaded offset-run metrics and recovery calculations.
- `results/stanley_heading_recovery.csv` — uploaded heading-run metrics and recovery calculations.
- `results/stanley_steering_cap_tradeoff.csv` — the paired +55° steering-cap result.
- `results/stanley_softening_low_speed.csv` — uploaded softening comparison.
- `results/charts/` — charts generated from these summary tables.

Included charts:

- [Pure Pursuit CTE MAE by lookahead](../results/charts/pure_pursuit_cte_mae.png)
- [Pure Pursuit CTE along route at 25 km/h](../results/charts/pure_pursuit_cte_vs_route_25kmh.png)
- [Stanley first-50-metre CTE MAE by gain](../results/charts/stanley_gain_cte_mae.png)
- [Selected Pure Pursuit and Stanley configurations](../results/charts/controller_comparison_first50m.png)
- [Stanley gain-sweep CTE along the route](../results/charts/stanley_gain_cte_vs_route.png)
- [Stanley CTE after positive heading disturbances](../results/charts/stanley_heading_cte_vs_time.png)
- [Stanley CTE MAE by lateral offset](../results/charts/stanley_offset_cte_mae.png)
- [Stanley maximum CTE by completed heading disturbance](../results/charts/stanley_heading_max_cte.png)
- [Low-speed effect of Stanley softening](../results/charts/stanley_low_speed_softening.png)

The attached Stanley raw logs are included under `results/raw/stanley/`; the 25 km/h Pure Pursuit run files are in `results/`. Pure Pursuit raw logs for 20 and 30 km/h were not with this package; add them before claiming independent reanalysis of those historical figures.
