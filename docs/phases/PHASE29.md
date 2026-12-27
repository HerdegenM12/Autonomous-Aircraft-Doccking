# Phase 29 | Future tanker position

From the repository root, run the following once per MATLAB session to enable the study launchers and helper functions. Generated reports go to `results/`.

```matlab
addpath('src')
aar_paths
```

Run `main_phase29`. The script generates a 600-second tanker track, prints a table and exports a self-contained HTML report. A new report uses a unique name if Phase29_Results.html already exists. If MATLAB Online cannot launch a local browser, download the HTML file named in the Command Window and open it locally.

To explore without MATLAB, open [Phase29_Reference.html](../reports/Phase29_Reference.html). It contains an independent numerical example of the default straight track. Select a horizon and move the time slider. **Inspect outage** jumps to the last missed update. The forecast made at 302.2 s uses a report aged 2.4 s and is scored at 332.2 s for a 30 s horizon.

## What the receiver can infer

The existing Phase 28 controller uses current tanker position and velocity. Its climb scheduler estimates time to reach the required altitude and close the horizontal gap. Phase 29 runs separately to estimate where the tanker will be at a chosen future time. It does not alter either aircraft, the 1,500 m trailing station, or the hold conditions. Keep using main_phase28 for the receiver flight and replay.

A report contains north, east and down position in metres and the corresponding velocity components in m/s. Both methods project in three dimensions at constant velocity.

- **Latest report** uses the last available position plus its velocity times the sum of the report age and forecast horizon.
- **Kalman estimate** uses a separate instance of the project's six-state navigation filter for the tanker. It updates the estimate at report time, propagates through missing reports, then advances by the fixed delay and the forecast horizon. The assumed white acceleration intensity is 0.035 m²/s³. No receiver filter state is shared.

At a steady northbound 300 kt, a 30 s forecast moves approximately 4,630 m north of the current estimated position. A perfect constant-velocity forecast is expected to match a straight, constant-speed log to numerical precision. Any change of velocity after issue can invalidate that assumption. The model cannot know a turn before it appears in the reports.

## Experiment

The ideal channel receives exact reports at 5 Hz. The degraded channel adds independent Gaussian measurement noise with per-axis standard deviations of 3 m and 0.15 m/s, a fixed 0.4 s latency and a source outage from 300 s up to 302 s. These are simulated test settings. Seed 14001 sets the noise independently of the aircraft path. Shorter runs may end before the outage.

The forecast function receives only the reports. At decision index i, the degraded run can read through row i minus 2. A separate scoring pass reads later truth. Predictions without an initial fix or with no future truth are excluded from the statistics. At each horizon the two estimators use identical valid times. The zero-second horizon measures current-state accuracy. P95 uses the nearest rank of the sorted three-dimensional errors. RMS is the square root of the average squared 3D distance. Overlapping forecasts are correlated.

## MATLAB examples

Use an existing Phase 28 track in the workspace and inspect one prediction.

```matlab
study29 = run_phase29(study28.tanker,600,14001,[0 5 10 30 60]);
disp(study29.summary)
i = find(study29.t==120,1);
j = find(study29.horizons_s==30,1);
disp(study29.noisy.filtered(i,:,j)) % forecast at 120 s for 150 s, NED
disp(study29.noisy.actual(i,:,j))   % recorded position at 150 s, NED
report29 = phase29_browser(study29);
```

For a separate test on the existing reproducible Flight 18 maneuvering path, run the following. The reference table covers the straight run only. The maneuvering path takes longer to compute.

```matlab
turn29 = run_phase29('flight18',600,14001,[0 5 10 30 60]);
disp(turn29.summary)
phase29_browser(turn29);
```

For headless testing, run `run(fullfile('tests','test_phase29.m'))`. The test checks a noiseless trajectory, missing and delayed updates, the scoring window, navigation stream isolation and whether changing a future packet affects any earlier prediction. The reference CSV in tests is from an independent calculation, not a MATLAB run. The MATLAB source passed static syntax checks. Run the MATLAB test before relying on local results.

## Interpreting the reference

On the default degraded straight track the latest report and Kalman estimate produced 30-second RMS errors of 9.36 m and 4.16 m. At 60 seconds those errors rose to 16.23 m and 8.07 m. These are forecast errors for the tanker centre. They do not measure station error, contact accuracy or a reduction in rendezvous time. Evaluate the maneuvering case separately because filter lag and the constant-velocity assumption can dominate during turns.
