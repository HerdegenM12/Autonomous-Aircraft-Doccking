# Phase 34 | Receiver navigation validation

Use the repository root as MATLAB's Current Folder. The two main scripts set up their own paths. For direct function calls in a fresh session, run `addpath('src')` followed by `aar_paths`. Generated reports go to `results/`.

**The simulated aircraft held station in 19 full flights. The receiver's own estimates did not confirm 120 consecutive seconds in any of those logs.** The study applies the original four station limits to both state histories at the same times. The independent results below concern the Phase 33 straight tanker missions. The earlier tanker forecast studies remain separate.

## How to inspect the result

Open [Navigation34.html](../reports/Navigation34.html) in a browser to see the precomputed runs without MATLAB. Choose a flight, inspect the hold or outage, and move the slider to see the values at each time. The hold plot shows the final 125 seconds or the available portion of a shorter flight. Full-flight scores use every eligible sample.

To score a custom flight in MATLAB, set the Current Folder to the extracted project. Run `main_phase33` and complete a mission. Then enter `main_phase34`. It uses the last completed study33 in the workspace, even if the editor fields have since changed. If no Phase 33 study exists, it computes the default once. The command prints the mission, summary, segment table and integrity checks, then exports the single-flight report. If the browser cannot open in MATLAB Online, download the HTML file indicated in the Command Window and open it locally.

For a graphics-free run, choose one of the following commands.

```matlab
nav34 = run_phase34(study33);            % existing simulation, no reintegration
nav34 = run_phase34();                   % fresh default
nav34 = run_phase34(fullfile('scenarios','Eastbound.json'));
```

`nav34.history` contains the paired series. `nav34.segments` separates fixes, turns, climbs, outage and actual in-station samples. `nav34.checks` gives the largest reconstruction discrepancies and the longest time both histories satisfied the hold together. `nav34.holdStatus` is separate from the flight result. Use `phase34_browser(nav34)` to open the report independently.

## Independent findings

The 20 cases comprise the default, eastbound and short station presets, eight seeded receiver draws, eight seeded dual-aircraft draws and one deliberate 12-second timeout. There were 352,600 samples in all, including 180 missing measurement updates across 18 flights. The QuickCheck and timeout logs ended before the outage. The table pools squared 3D errors over samples, so longer flights contribute more observations.

| Segment | Samples | Position RMS (m) | Velocity RMS (m/s) |
|---|---:|---:|---:|
| Calibrated measurements at valid fixes | 352,420 | 5.203 | 0.260 |
| Filtered estimates at the same fixes | 352,420 | 0.572 | 0.182 |
| Turns | 6,011 | 0.794 | 0.928 |
| Climbs | 132,050 | 0.567 | 0.171 |
| Missed updates | 180 | 0.638 | 0.279 |
| Inside the true station limits | 11,457 | 0.578 | 0.136 |

The estimates improved position RMS in all 20 cases and velocity RMS in the 19 complete flights. The short timeout samples only the opening maneuver. The maximum observed position error over the two-second outages was 1.355 m. These outages all start at the same simulated time and do not establish a bound for other conditions.

### Why the two hold timers disagree

The original flight test uses true receiver position and velocity. The offline second check substitutes the estimated six-state receiver vector while retaining the exact tanker broadcast, same target and same clock. Both require 3D station error at most 15 m, absolute vertical error at most 2 m, 3D relative speed at most 0.20 m/s and absolute range error at most 5 m. The 5 Hz timer needs 601 consecutive accepted samples for a 120 s interval. The original separation review remains independent.

- The default true hold was 120.0 s. The longest estimated hold was 10.0 s. At 2,068.2 s, true relative speed was 0.112 m/s and estimated relative speed was 0.242 m/s. The latter would reset the timer.
- Across the 19 full logs, the longest uninterrupted estimate-based intervals ranged from 6.8 to 14.8 s. A true hold and an estimate-based hold answer different questions. The estimate comparison never changes the simulated flight.
- The estimated check rejected 1,399 of 11,457 samples that met the true limits. The speed limit accounted for 1,348 of those rejections. There were 61 range rejections, nine vertical rejections and zero 3D position rejections. Multiple limits can fail on one sample. In the opposite direction, 98 samples appeared acceptable despite failing the truth check.
- Each full simulation stops at the first whole-second boundary after the truth hold. The experiment cannot establish what would have happened had the flight continued. The estimated timer was evaluated afterward and never controlled termination.

### Definitions and scope

The measurement comparison uses the receiver's recorded bias-corrected sensor data and only times with real fixes. Altitude error is minus the down-axis error. Course difference is wrapped before RMS. P95 is the nearest-rank 95th percentile. The turn label uses at least 5° absolute bank and climb uses more than 1 m/s upward speed. These are diagnostic labels. Segments overlap. Hold includes all truth-inside samples, including shorter visits. Recovery measures time from the first restored fix to the beginning of two continuous seconds within 5 m of truth. This is a diagnostic criterion only. NaN or a dash means the window was absent or recovery could not be established.

The receiver filter receives no fixes from 300 s through 301.8 s. Its state propagates during those ten updates. The tanker report is still exact in Phase 33. The position and velocity errors in this study are independent of the Phase 29–32 tanker forecast report. No threshold, estimator, controller, replay or flight scoring code has been changed.

## Verification and reruns

Each MATLAB audit checks timestamps, missing reports, body-to-NED coordinates, tanker and station consistency, truth scoring and an independent per-axis replay of the filter from the logged measurements. Corrupted inputs stop the audit. Numerical integrity checks and successful simulated holds should not be interpreted as navigation qualification.

```matlab
addpath(fullfile(pwd,'tests'))
test_phase34                         % short flight, outage and corrupted logs
[summary34,segments34] = phase34_matrix();  % optional full 20-case rerun
% Alternatively run the full matrix once with reference comparisons
results34 = test_phase34_matrix();
```

The included reference tables in validation/reference are phase34.csv and phase34_segments.csv. A separate C++ numerical integration and Python scoring pass regenerated the Phase 33 cases, matching all archived completion and stop times. Replaying the measurements with a full six-state Joseph covariance update agreed with the independent per-axis state calculation to within 3e-11 in the logged SI components. A future measurement perturbation left earlier outputs unchanged. Browser report controls were exercised with a JavaScript canvas harness. MATLAB files were syntax checked, but native MATLAB execution remains unverified.

The immediate validation priority is the disagreement in relative speed near station. Keep the original limits as a common benchmark when evaluating any future change.
