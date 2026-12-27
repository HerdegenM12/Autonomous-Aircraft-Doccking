# Phase 25 | Scheduled trailing flight and probe contact

From the repository root, run the following once per MATLAB session to enable the study launchers and helper functions. Generated reports go to `results/`.

```matlab
addpath('src')
aar_paths
```

Flight 18 held the trailing position for 146.6 s, entered the basket and touched the cone wall. The first touch was 0.137 m short of the throat plane. No case reached the throat. The study records geometric events only. It contains no latch, fuel flow or contact force model.

## Running in MATLAB

Run the following for one demonstration.

```matlab
main_phase25
```

The replay opens paused at first touch. Choose **Last 3 s** for quarter-speed playback. **Hose detail** shows the basket and tip, **Pair close-up** shows both aircraft and **Restart** returns to the start of the flight. The fixed dimensions apply to every camera. Use the following commands for the full numerical test and replay.

```matlab
run(fullfile('tests','test_phase25_trailing.m'))
disp(study25.summary)
main_phase25
```

The test adds the required paths. It retains one scene in memory and writes no large flight logs. The main script reuses this scene within the workspace. Run `clear study25` to force a fresh demonstration after editing the model. Reference CSV files are in the separate full Phase 25 archive. This compact GitHub package computes its own flight histories.

## Schedule and verification

The earlier Phase 24 side-by-side scenario is preserved in the separate full project archive. This compact package uses the Phase 25 trailing plan. Tanker A starts at 9,000 m, varies its motion during the first hour and then follows its own scheduled northbound track at East 1,000 m. Receiver B starts at 1,000 m and 44.704 m/s, with its original East 1,000 m registration applied once. It retains the provisional comparison polar, thrust law, speed cap and Kalman filter for its own navigation. The altitude reference is 8,990.25 m. Its speed reference changes from 156 m/s to 154.3333 m/s at 6,764 s and rises by 0.5 m/s from 6,920 through just before 7,080 s. Both aircraft integrate their states independently. No position, prediction or contact information from the other aircraft enters either control loop.

Before the speed increase, the intended position of B is approximately 149.68 m behind and 9.75 m below A. The three-dimensional target range is 150 m. The Phase 24 scorer requires range within 5 m of target, signed displacement error norm at most 15 m, vertical error at most 2 m and relative speed at most 0.2 m/s. The longest uninterrupted run through 6,920 s is measured on the 5 Hz clock. The schedule continues even when the hold fails. This is an offline experiment. The 1,000 m caution and 750 m warning thresholds remain enabled and all 15 cases trigger a warning.

The numerical test also checks the initial conditions, missing fixes, speed and altitude limits, angle of attack, bounded throttles, integrated NED velocity and mechanical work. Maximum allowed NED integration discrepancies are 0.01 m for A and 0.05 m for B. Work residual limits are 1,000 J for A and 1 J for B.

## How contact is scored

The original shapes are scaled once by centerline length, 70.51 m for A and 8.92 m for B. The prescribed 48-chord hose is 29.3792 m long. The 24-sided basket has a 0.48 m opening radius, 0.384 m depth and 0.072 m throat radius. A rigid 2 m probe extends from the receiver nose. These dimensions are simulation assumptions.

After both flights finish, the code transforms the point tip into the basket frame at each candidate sample. Segment clipping against the polygonal frustum checks the intervals between samples using linear interpolation in this local frame. Crossing the open mouth records entry. The first contact with a side or rim is classified as **cone**. A forward crossing of the throat opening following entry is classified as **throat**. **Miss** means neither surface event occurred. The synthetic centered path should enter at 0.27 s and cross the throat at 0.75 s. Separate tests cover wall contact, a wide miss and an entry that stops short.

Only the display copy ends at first touch. The last pose is interpolated. The independent free-flight states after contact have no coupled physical interpretation. The local interpolation and point-tip assumption limit accuracy. The model omits probe shaft and airframe clearance, wake effects, hose motion under load, mechanical capture and fuel transfer. The numerical checks do not establish safe operation or physical validation.

## Expected results

The independent Python implementation produced the following reference values. The ten new or modified MATLAB files passed static lint. Native MATLAB execution is still pending.

| Flight 18, sensor 14001 | Reference |
|---|---:|
| Trailing hold before the speed increase | 146.6 s |
| Mouth entry | 7,079.171 s |
| First wall touch | 7,079.673 s |
| CG range at touch | 70.995 m |
| Distance short of the throat plane | 0.137 m |
| Radial offset from the basket axis | 0.217 m |
| Tip distance from throat center | 0.257 m |

Halving the receiver integration step from 0.10 to 0.05 s changed the first touch time by about 0.00002 s and preserved the classification. The sample clock remained at 5 Hz. Reported timing precision describes the calculation only.

| Outcome | 120 s hold met | Hold missed | Total |
|---|---:|---:|---:|
| Cone touch | 7 | 2 | 9 |
| Miss | 4 | 2 | 6 |
| Throat reached | 0 | 0 | 0 |
| Total | 11 | 4 | 15 |

The first eight cases retain the Phase 24 seed pairs. Seven additional cases reuse tanker 18 with sensor seeds 14002 through 14008. These are paired comparisons with eight tanker histories and eleven receiver histories. The counts cannot be interpreted as independent success probabilities. The separate full project archive includes a reference CSV with timing and CG separation at first touch or, for a miss, at the sampled instant closest to the throat center.

## File changes

- Created `studies/main_phase25.m`, `src/simulation/trailing_flight_test.m`, `src/refueling/inspect_probe_replay.m`, `src/refueling/probe_contact.m`, `tests/test_phase25_trailing.m`, `results/phase25_python_reference.csv` and this guide.
- Modified `src/simulation/simulate_tanker_random.m` and `src/simulation/simulate_receiver_navigation.m` to accept the optional trailing plan.
- Modified `src/visualization/hose_drogue_geometry.m`, `src/visualization/shared_replay_frame.m`, `src/visualization/show_shared_replay.m` and `README.md`.
- Retained all other project files, including aircraft meshes, plant equations, navigation filter, separation monitor and Phase 24 tests. No deletions.
