# CARLA Lateral Controller Experiments

Pure Pursuit and Stanley path tracking, evaluated in CARLA with the same longitudinal PID controller.

This is an educational simulation project, not a complete autonomous-driving system. It does not include perception, obstacle avoidance, traffic-light handling, or a safety case for real vehicles.

## What is in this repository

- `pure_pursuit_long_route.py` — Pure Pursuit + PID experiment script used for fixed-lookahead trials.
- `compare_pure_pursuit_runs.py` — results-comparison utility for runs at the same route and speed.
- `stanley_with_pid.py` — Stanley + PID experiment script.
- `common.py` — shared PID, route-generation, coordinate, and vehicle-geometry helpers .
- `results/` — measured sweep tables, robustness tables, and charts.
- `docs/RESULTS.md` — interpretation, comparison limits, and source notes for the reported results.
- `tests/` — offline tests for controller math and sign conventions.

The Pure Pursuit raw logs in this repository cover the 25 km/h lookahead sweep. Results at 20 and 30 km/h are reported from earlier runs on the same route. The Stanley summary tables were assembled from the metrics CSVs.

## Environment

The runs were made with CARLA 0.9.16, Python, a Tesla Model 3, Town10HD_Opt, synchronous simulation, and a 0.05 s timestep. The CARLA Python API must match the simulator version. Spawn 4, route ID `d5556c3d5154`, and the same longitudinal PID were used for the principal lateral-controller experiments.

The PID settings in `common.py` are \(K_p=0.20\), \(K_i=0.03\), and \(K_d=0.01\), with a 0.30 s derivative-filter time constant and a \(\pm50\) integral clamp. Keep these fixed when comparing lateral controllers.

Install the Python plotting dependency:

```powershell
python -m pip install -r requirements.txt
```

Start CARLA, then run from this directory. Tags must be unique because results are written beneath `results/` and existing files are not overwritten.

```powershell
python .\pure_pursuit_long_route.py --speed 20 --spawn 4 --duration 18 --route-length 200 --allow-junctions --lookahead 5 --tag L5_20_r2
python .\stanley_with_pid.py --speed 20 --spawn 4 --duration 18 --route-length 200 --allow-junctions --gain 1.0 --tag K1_20_r2

```
Run different experiments with this ref --speed 30 --spawn 4 --duration 18 --route-length 200 --allow-junctions --gain 1.0 --start-offset- 0 --heading-offset-deg 0  --tag K1_30_ref
By default start-offset and heading-offset-deg are zeros, try with offset-0.5/1/2 m and heading-offset-deg- 15/30/45 (degrees) and compare performance metrics.

The scripts create a per-run log, metrics summary, and reference-route CSV. A requested route length is an upper bound for route generation, not a promise that the path is exactly that long. The 200 m requests in these experiments produced a 191.814 m reference route.

Run the offline tests without CARLA:

```powershell
python -m unittest discover -s tests
```

## Controller equations

Both scripts calculate steering independently of the longitudinal PID. The PID produces throttle or brake; the lateral controller produces a steering command. CARLA steering is normalized and clipped by `common.MAX_STEER_COMMAND` (the standard experiment setting is 0.35, not an angle in degrees).

The steering command is capped at 0.35 (≈24.5° wheel angle) to maintain realistic, stable steering behaviour at speed. Following the 55° heading-offset-deg failure, I investigated whether the limitation was in the controller or the max_steering command by temporarily increasing the cap to 0.7. The vehicle recovered (CTE MAE improved from 0.80 m to 0.18 m), confirming the failure was max_steering command limited rather than controller-limited. However, the higher cap produced harsh steering corrections /jerky that is unsuitable at 30 km/h, so the original 0.35 cap was restored, accepting a recovery envelope of approximately 50°


### Pure Pursuit

Pure Pursuit selects a target point a lookahead distance \(L_d\) ahead on the route. Let \(\alpha\) be the signed angle from the vehicle's rear-axle heading to the target point, \(L\) the wheelbase, and \(\delta\) the requested front-wheel angle:

\[
\delta = \operatorname{atan2}\left(2L\sin(\alpha), L_d\right)
\]

The implementation normalizes the wheel angle by the vehicle's maximum steer angle, then clips the result to the configured CARLA steering-command limit.

### Stanley

Stanley combines route-heading error with front-axle cross-track error:

\[
\delta = \operatorname{wrap}\left(e_\psi -
\operatorname{atan2}\left(k e_f,\; v+v_0\right)\right)
\]

Here \(e_\psi\) is route yaw minus vehicle yaw, \(e_f\) is front-axle cross-track error, \(k\) is the Stanley gain, \(v\) is speed in m/s, and \(v_0\) is the softening speed. The tested setting was \(v_0=1\) m/s. Softening avoids an unbounded or overly strong cross-track term near zero speed.

The project code uses **positive CTE for right of the path**, **positive heading error for route yaw minus vehicle yaw**, and **positive steering to turn right**. Thus a vehicle right of the path has positive CTE and the Stanley cross-track term commands a leftward correction. Heading-offset logs may have the opposite sign to the requested spawn yaw offset because heading error is route yaw minus vehicle yaw.

The common comparison metric `cte_m` is measured at the vehicle centre. Stanley uses `front_cte_m` to steer. These values are intentionally both logged; do not compare Stanley front-axle CTE to Pure Pursuit centre CTE as if they were the same measurement.

## Results at a glance

### Pure Pursuit lookahead sweep

Lower lookahead gave lower measured centre-CTE MAE in all nine speed/lookahead combinations. The 5 m setting was the most accurate of the tested options; 7 m generally reduced steering variation. This is a route- and speed-specific result, not a universal tuning rule.

| Speed | Lookahead | CTE MAE | CTE RMSE | Maximum \(|CTE|\) |
|---:|---:|---:|---:|---:|
| 20 km/h | 5 m | 5.45 cm | 6.63 cm | 14.50 cm |
| 20 km/h | 6 m | 6.72 cm | 8.27 cm | 19.86 cm |
| 20 km/h | 7 m | 7.98 cm | 9.94 cm | 25.10 cm |
| 25 km/h | 5 m | 5.40 cm | 7.22 cm | 16.15 cm |
| 25 km/h | 6 m | 6.74 cm | 9.06 cm | 21.69 cm |
| 25 km/h | 7 m | 7.98 cm | 10.77 cm | 27.73 cm |
| 30 km/h | 5 m | 5.41 cm | 7.77 cm | 17.34 cm |
| 30 km/h | 6 m | 6.85 cm | 10.00 cm | 24.39 cm |
| 30 km/h | 7 m | 8.39 cm | 11.84 cm | 30.98 cm |

### Stanley gain sweep

The measured gain sweep covers \(k=0.5,\ 1.0,\ 2.0\) at 20, 25, and 30 km/h. The lowest first-50-metre CTE MAE among the three tested gains was at \(k=0.5\) at 20 km/h, \(k=1.0\) at 25 km/h, and \(k=2.0\) at 30 km/h. These are single runs and should be treated as provisional tuning results.

| Speed | \(k=0.5\) first-50 m MAE | \(k=1.0\) first-50 m MAE | \(k=2.0\) first-50 m MAE |
|---:|---:|---:|---:|
| 20 km/h | 2.85 cm | 4.50 cm | 6.61 cm |
| 25 km/h | 8.20 cm | 2.93 cm | 4.27 cm |
| 30 km/h | 13.67 cm | 6.62 cm | 2.18 cm |

See `docs/RESULTS.md` for full-run metrics, the controller comparison, offset and heading recovery, the steering-cap experiment, low-speed softening results, caveats, and chart links.

## Safety and interpretation

- A collision-free run is not proof that the vehicle stayed within a lane. Lane-invasion events were not recorded in the logs; visual inspection was used for some runs.
- The scripts include a cross-track cutoff at 2.5 m. A run stopped by that guard is an incomplete tracking run, not a completed 18-second result.
- `start_offset_m` is displacement from the selected spawn transform. The baseline spawn is already about \(-0.1\) m centre CTE, so requested \(+\) and \(-\) offsets do not produce symmetric actual starting errors.
- Heading rotation also changes front-axle CTE while the vehicle centre remains fixed.
- Results are from one route and mostly one trial per configuration. Repeatability, other routes, traffic, and real-world behaviour have not been established.

## Project status

Pure Pursuit and Stanley are implemented for simulation experiments. Stanley has been exercised with gain, speed, lateral-offset, heading-offset, and steering-cap variations. MPC has not been implemented. The 25 km/h Pure Pursuit metrics can be checked against included raw logs; add the original raw files for 20 and 30 km/h before claiming an independent reanalysis of those rows.
