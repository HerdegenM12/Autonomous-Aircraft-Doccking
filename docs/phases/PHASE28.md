# Phase 28 | Receiver energy management

From the repository root, run the following once per MATLAB session to enable the study launchers and helper functions. Generated reports go to `results/`.

```matlab
addpath('src')
aar_paths
```

Run `main_phase28`. The launcher runs three separate 6-DOF simulations before opening the adaptive replay. It prints progress every 600 simulated seconds. Edit the altitude, heading, seed and viewer at the top of the launcher. The default reproduces the 100 m, 340° start with seed 14001.

To compare flights without opening any graphics, run

```matlab
[study28,comparison28,baseline28,fixed28] = run_phase28(100,340,14001);
disp(comparison28)
```

Use `replay26(study28,'browser')` to export the existing adaptive flight to HTML. Use `replay26(baseline28,'auto')` to replay the baseline. To inspect thrust and climb constraints without plots, run `env28 = phase27_envelope(study28,false);`. Its logged flight uses the changing rate limit. The steady survey shows the upper limit of 5 m/s.

## Which part takes the longest?

The tanker flies north at 9,000 m and 154.33 m/s. The receiver starts 2,500 m south and 1,000 m east at 110 m/s. Its horizontal speed command can reach 156 m/s. That leaves about 1.67 m/s of closing speed after alignment. Losing another kilometre during a turn can add roughly ten minutes. Spending more energy climbing while the receiver falls behind can delay the hold.

At each 0.2 s update the adaptive controller estimates two times from the current broadcast and filtered receiver state.

1. Divide the remaining positive altitude difference by the original 3 m/s climb limit.
2. Divide the remaining positive along-track gap to the moving station by the difference between 156 m/s and tanker speed. This optimistic estimate ignores a remaining turn, lateral motion, acceleration and speed taper.

When the first time exceeds the second by more than 120 seconds, the controller starts raising the limit. It reaches the full allowance at a 360-second difference. These thresholds are tuning choices, separate from the hold timer. Extra climb is allowed up to 5 m/s subject to a target of 60% of estimated specific excess power. A course error above 10° or a speed shortfall above 3 m/s returns the target limit to 3 m/s. The limit changes by at most 0.05 m/s each second. The original 80% power bound, speed blend and altitude capture remain active. Actual vertical velocity can briefly exceed the command.

The tanker route, lateral controller, navigation noise, two-second measurement outage and success criteria remain the same across strategies. There is no future trajectory input. This comparison covers the straight route only.

## How to read the results

A pass requires 120 continuous seconds at the moving station 1,500 m behind and 100 m below the tanker, with no separation alerts. The gate requires station error at most 15 m, absolute vertical error at most 2 m, relative speed at most 0.2 m/s and absolute range error at most 5 m. The endpoint is station keeping. Hose contact is outside this experiment.

`Completed_s` includes the hold. The log can extend to the next whole second. `Saved_s` uses the baseline completion time and is undefined if either run fails. `AboveBaseCap_s` counts time with a limit above 3 m/s, including intervals with a lower climb request. `study28.receiver.history` logs the limit, request, measured climb, unused thrust and both timing estimates.

![Comparison of the default climb profiles and time saved on the 40-case grid](../figures/Phase28_Results.png)

## Independent numerical checks

The reference uses a separate C++ implementation of the straight-track equations with matched pseudorandom inputs. Its baseline reproduced the reported MATLAB completion time of 3,163 s and the 40 archived baseline stop times. All 162 independent runs across 54 sets of conditions achieved the hold. The reference reports sampled minimum range. MATLAB also checks separation between samples. The MATLAB source was syntax checked, but the new MATLAB runs have not been executed here.

| Default run | Completion including hold | Peak throttle | Minimum unused thrust |
|---|---:|---:|---:|
| Original 3 m/s | 3,163.0 s | 96.70% | 98.6 N |
| Fixed 5 m/s | 2,104.2 s | 99.20% | 25.8 N |
| Adaptive | 2,188.0 s | 95.70% | 128.4 N |

On the 40-case grid the adaptive limit reduced time in 6 cases and tied in 34. Fixed 5 m/s reduced time in 6, tied in 8 and increased time in 26. At 100 m and 90° with seed 14001 the fixed limit added 31.8 seconds. Across ten seeds at 100 m and 340°, adaptive savings ranged from 970.6 to 978.8 seconds. Starts at 8,800 and 9,100 m still reached full throttle during acceleration for up to 133.2 seconds with the baseline and adaptive strategies. These results are specific to the modeled aircraft, still air, ideal tanker broadcast and starting geometry.

## MATLAB verification

Run these separately from the project root. The first uses short timeouts to test the controllers and matching inputs. The second runs 120 full simulations and retains the comparisons in `matrix28`.

```matlab
run(fullfile('tests','test_phase28.m'))
run(fullfile('tests','test_phase28_matrix.m'))
```

The independent reference CSV includes five example cases, the 40-case grid and nine additional seed trials. Run `main_phase26` to use the original launcher with its own defaults. For a fair time comparison use the matched baseline in `comparison28`.
