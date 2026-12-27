# Navigation assessment | Phases 29–32

From the repository root, run the following once per MATLAB session to enable the study launchers and helper functions. Generated reports go to `results/`.

```matlab
addpath('src')
aar_paths
```

**The straight-track forecast is much more accurate than the same forecast in a turn.** At 30 seconds ahead, the filter reduced straight-track RMS error from 9.36 m to 4.16 m. On the maneuvering Flight 18, it increased RMS error slightly, from 64.56 m to 65.09 m. The two estimators both extrapolate at constant velocity. Filtering improves the current state estimate but cannot supply a future turn.

![Forecast error, empirical radius, delay and outage comparison](../figures/Phase32_Results.png)

## Using the package

The included results are ready to inspect. No MATLAB run is required to view the image or CSVs. The study runs offline and leaves the receiver controller, replay, tanker generator and Phase 28 defaults unchanged. Phase 33 is separate.

For a fresh MATLAB run, use `main_phase32`. It runs all four phases without opening any figures and leaves `study32` in the workspace. MATLAB generates Flight 18 with the existing 6-DOF model. The additional calibration trials were precomputed, so the launcher only reads their fixed radii. The optional commands below use the existing Phase 29 browser report for either track.

```matlab
phase29_browser(study32.phase29)
phase29_browser(study32.phase30.turn)
disp(study32.phase31.pooled)
disp(study32.phase32.outages)
```

The HTML reports show position forecasts and errors. The uncertainty and link results are in the tables. To check MATLAB against the independent calculations in one pass, run `run(fullfile('tests','test_phase32.m'))` from this directory. It also invokes the Phase 29 regression. The MATLAB source passed static syntax checks. Native MATLAB execution remains unverified.

## Phases 29 and 30 | Matched predictions

The tests use two 600 s tracks at 5 Hz, the original 300 kt straight flight at 9,000 m and the existing maneuvering Flight 18. The route, truth states and future samples never enter the predictor. Matched noise uses seed 14001, 3 m position noise and 0.15 m/s velocity noise per axis. The degraded channel adds 0.4 s delay and a gap from source time 300 s up to 302 s. Perfect reports are also scored. Both forecasts compensate for report age and exclude unobservable future endpoints.

| Lead (s) | Straight filtered RMS (m) | Flight 18 filtered RMS (m) | Flight 18 filtered P95 (m) |
|---:|---:|---:|---:|
| 0 | 0.63 | 0.63 | 0.98 |
| 5 | 1.01 | 2.61 | 5.17 |
| 10 | 1.59 | 8.60 | 17.32 |
| 30 | 4.16 | 65.09 | 129.80 |
| 60 | 8.07 | 214.96 | 405.52 |

The full Flight 18 numbers include both turns and low-rate segments. Restricting the 30 s forecast to times when absolute measured truth course rate at issue is at least 0.05 degrees/s gives 99.07 m RMS. The threshold only groups scores. It does not affect predictions. All errors are 3D Euclidean distances to the simulated tanker centre, not receiver station error.

## Phase 31 | How reliable are the uncertainty bounds?

- **Model radius** propagates the filter's state covariance from packet time through latency and forecast lead. Missed updates already enlarge the covariance. The per-axis position variance is Ppp + 2u Ppv + u² Pvv + qu³/3 with u in seconds and q = 0.035 m²/s³. Multiplying the position standard deviation by 2.79548 gives a nominal 95% 3D radius under isotropic Gaussian errors. At 30 s, the median radius was 51.31 m. In the second half, observed coverage was 100% on straight flight and 48.78% on Flight 18.
- **Within-flight radius** uses the first portion's 95th percentile, excluding any forecast whose target reaches 300 s. Scoring starts with forecasts issued at 300 s. Observed Flight 18 coverage at 30 s rose to 76.46%. The two portions contain different maneuvers.
- **Pooled radius** uses the 95th percentile from 19 additional fixed trials per class, evaluated on 10 disjoint trials per class. At 30 s the straight radius was 6.84 m with 95.16% observed coverage. The maneuvering radius was 159.83 m with 96.32% coverage overall and 90.70–100% across individual flights. On Flight 18 alone this radius covered 98.17% of the full run. These sets and windows differ from the split-sample test above.

The pooled radii apply to the specified channel and track class only. Larger regions communicate greater uncertainty without reducing forecast error. Overlapping samples are correlated. Coverage is empirical and does not guarantee accuracy on a new flight, a different outage or custom routes.

## Phase 32 | Communication stress tests

The no-loss tests use fixed delays of 0, 0.4, 1, 2 and 5 s. Scoring starts at 5 s for all cases to align the windows. Flight 18 current-position RMS grew from 0.60 m to 2.29 m between 0 and 5 s of delay. Separate tests hold delay at 0.4 s and suppress consecutive reports starting at source time 300 s.

| Outage (s) | Peak straight error (m) | Peak Flight 18 error (m) | Flight 18 error at first restored fix (m) |
|---:|---:|---:|---:|
| 2 | 0.51 | 0.56 | 0.37 |
| 10 | 1.05 | 4.42 | 2.06 |
| 30 | 2.59 | 10.90 | 6.01 |
| 60 | 4.96 | 90.41 | 4.77 |

Outage metrics describe current position over missing arrivals. Recovery measures the time from first restored report to the start of a two-second interval continuously within 5 m. This diagnostic threshold is an assumption. A zero value means the first restored fix began a qualifying interval. Each outage duration uses one start time per track, so peaks are examples, not worst-case limits. Jitter and out-of-order packets are outside this test.

## Reproducibility

The validation folder includes the independent Python calculations and numerical tables. These require Python 3, NumPy and SciPy only for regenerating reference data. The MATLAB study runs without Python. From the validation folder, `python verify32.py` and `python calibrate32.py` each write results to a new temporary directory and print its path. The independent integration uses the project's tanker force, moment, trim and tracking equations with SciPy RK45. Refining the maximum integration step from 0.5 s to 0.2 s changed sampled Flight 18 positions by less than 0.0001 m. The separate information-form navigation calculation reproduced the prior Phase 29 reference RMS and P95 values within 0.000001 m.

- `tests/independent_reference29.csv` contains the original straight case.
- `validation/reference/phase30.csv` separates turn and low-rate scores.
- `phase31.csv` in that directory contains split-sample coverage. `calibration.csv` supplies frozen cross-flight radii and `heldout.csv` lists individual test runs. Calibration uses seeds 1–17 and 19–20. Evaluation uses 18 and 21–29. Report noise uses seed 14001 for trial 18 and 15000 plus trial ID otherwise. Straight trials share the path with different noise.
- `phase32_links.csv` contains 90 score rows for two tracks, nine link conditions and five horizons. `phase32_outages.csv` isolates the eight dropout windows.

The next design decision is how to handle uncertain long-horizon predictions during maneuvers. These measurements alone do not establish a guidance improvement, faster rendezvous or reliable contact.
