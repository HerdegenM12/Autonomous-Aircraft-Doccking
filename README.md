# MATLAB 6-DOF Aerial Refueling Research Simulation

Two independently integrated fixed-wing aircraft fly in a shared North-East-Down (NED) environment. The tanker begins at 9,000 m. A smaller jet receiver begins at 1,000 m and 44.704 m/s. The receiver climbs, approaches a scheduled trailing position, and makes a timed closing run toward an illustrative hose and basket. The study measures the receiver probe's geometric position relative to the basket. It does not model mechanical coupling or fuel transfer.

**Current result.** In the repeatable flight 18 demonstration, the receiver held the trailing position for 146.6 s, entered the basket, and touched its cone wall. The probe tip was 0.137 m short of the throat plane. In the 15 selected seed pairs, nine touched the cone, six missed, and none reached the throat. Eleven met the two-minute trailing hold. These values are numerical reference results from an independent Python implementation. Native MATLAB execution remains to be checked.

## Run the project

Open the extracted project folder as MATLAB's current folder. MATLAB and its standard numerical and graphics functions are required. No recorded flight files need to be downloaded.

```matlab
main_phase25
```

On a fresh workspace, this runs the synthetic geometry checks and one flight pair, then opens the replay at the first cone touch. In the viewer, choose **Last 3 s** for slow playback, **Hose detail** to inspect the probe and basket, or **Pair close-up** to see both aircraft. The main script reuses `study25` in the current workspace. After changing a parameter, run `clear study25` before `main_phase25`.

For the complete 15-case seed set:

```matlab
run(fullfile('tests','test_phase25_trailing.m'))
disp(study25.summary)
main_phase25
```

This computes complete trajectories in memory. The test is longer than the one-flight demonstration. Seeds are fixed, so rerunning the same case should reproduce its result within numerical tolerance. Several pairs reuse a tanker or receiver history, so the 15 outcomes are not independent success trials.

## What the code computes

```mermaid
flowchart TD
    A["Tanker random segments and scheduled track"] --> B["Tanker reference and controller"]
    C["Receiver speed and altitude schedule"] --> D["Receiver controller"]
    E["Noisy receiver fixes"] --> F["Receiver navigation filter"] --> D
    B --> G["Tanker 6-DOF force and moment integration"]
    D --> H["Receiver 6-DOF force and moment integration"]
    G --> I["Shared NED replay and separation scoring"]
    H --> I
    I --> J["Probe and basket geometry check"]
    J --> K["Interactive 3D replay"]
```

The two plants integrate forces and moments into body velocities, attitude, and position. The atmosphere, lift, drag, propulsion, mass, and inertia are represented in the flight models. The tanker receives smooth randomized course and speed references, then follows its own scheduled track. The receiver uses its own noisy navigation estimates and prearranged time-based speed and altitude references. Tanker measurements, future trajectory, probe contact, and basket position do not enter the receiver's controller. The geometry and safety reports are computed after the trajectories are integrated.

### Coordinates and units

Internal calculations use SI units. The flight state is NED position, body velocity, Euler attitude, and body angular rates. Positive down means lower altitude. The graphics convert NED position to East-North-Up for display. The receiver's local origin is registered once at East 1,000 m in the shared replay. Changing that offset changes their relative placement, not either aircraft's locally integrated motion.

### How the experiment reaches the basket

1. The tanker makes small smooth course and speed changes during the early flight. The receiver climbs under its own controller.
2. The tanker transitions to a scheduled northbound track. The receiver's altitude target is 8,990.25 m. Their intended relative position places the receiver roughly 149.68 m behind and 9.75 m below the tanker, giving a 150 m center-of-gravity range.
3. At a fixed time, the receiver switches from 156 m/s to the tanker cruise reference of approximately 154.33 m/s. A scheduled 0.5 m/s speed increase from 6,920 s to 7,080 s closes the remaining distance. This is a cooperative demonstration with fixed clocks, not an adaptive target tracker.
4. Finished trajectories are registered in one NED frame. The hold scorer measures signed position error, range, vertical error, and relative velocity. The independent separation monitor retains its 1,000 m caution and 750 m warning thresholds.
5. The pose replay uses fixed physical display dimensions for the aircraft, a 29.379 m hose, a polygonal basket with a 0.48 m mouth radius, and a 2 m probe. The tip is expressed in the moving basket frame. Segment clipping checks mouth entry, first cone-wall contact, and throat crossing between the 5 Hz samples. The replay stops at the first geometric touch.

The hose curve is prescribed display geometry and applies no force to either aircraft. A point-tip contact is not a complete collision or connection model.

## Development progression

The repository is a compact snapshot of the Phase 25 code. Earlier phase entry scripts and reports are kept in the separate full project archive. This table describes the development path; it does not imply that each earlier test is included here.

| Phases | Engineering advance |
|---|---|
| 1–6 | Project structure, atmosphere, propulsion, aerodynamics, 6-DOF equations, trim, climb and cruise checks |
| 7–13 | Smooth randomized tanker motion, recorded navigation, offline motion prediction and uncertainty scoring, separation monitoring, shared replay and system integration |
| 14–21 | Receiver navigation filter and assessment of thrust, loading, drag, altitude, and speed constraints; provisional jet performance studies |
| 22–24 | Independent two-hour flight histories, cooperative scheduled tracks, and a 150 m trailing or formation hold study |
| 25 | Scheduled trailing closure, fixed-size probe and basket geometry, event classification, and contact replay |

The engineering sequence checks basic motion and available performance before combining aircraft, then evaluates relative geometry after independent integrations. Prediction research from earlier phases is not a command source in this Phase 25 snapshot.

## Source map

| Location | Purpose |
|---|---|
| `main_phase25.m` | One-flight entry point and interactive replay |
| `tests/test_phase25_trailing.m` | Synthetic geometry cases, physical consistency assertions, and optional 15-case matrix |
| `simulation/simulate_tanker_random.m` | Tanker trajectory integration and optional `trailing` schedule |
| `simulation/simulate_receiver_navigation.m` | Receiver trajectory, simulated fixes, filter, and speed reference |
| `simulation/trailing_flight_test.m` | Paired runs, hold checks, numerical limits, and event summary |
| `simulation/score_shared_cruise.m`, `simulation/assess_separation_hold.m` | Registration and postflight relative-position scoring |
| `refueling/probe_contact.m`, `refueling/inspect_probe_replay.m` | Tip/basket intersection and first-contact display copy |
| `dynamics/`, `environment/`, `vehicles/`, `control/`, `navigation/` | Flight plant, atmosphere, parameters, controllers, and receiver filter |
| `visualization/`, `utilities/` | Meshes, hose geometry, coordinate transforms, and replay |
| `PHASE25.md` | Numerical reference and detailed geometry assumptions |

## Change a research scenario

Change one variable at a time first, and record the complete settings and seed with each result. Parameter edits must respect the aircraft trim and envelope checks. Avoid overwriting integrated states to create a desired outcome.

| Experiment | Edit or call | What to check |
|---|---|---|
| Tanker random behavior | Seed and `cfg.span`, `cfg.segment_s`, `cfg.memory` in `simulation/simulate_tanker_random.m` | Smooth references, bank, altitude, available thrust, and work balance |
| Receiver measurement uncertainty | Sensor seed, `cfg.sigma`, `cfg.q`, and `cfg.outage_s` in `simulation/simulate_receiver_navigation.m` | Fix rejection, position/velocity errors, hold duration, and contact class |
| Atmospheric conditions | `environment/atmosphere.m` and propulsion/aerodynamic parameters | Recompute trim, thrust margin, speed/angle limits, and climb capability; current atmosphere is limited to its defined range and still air |
| Receiver performance | `vehicles/research_jet_parameters.m`, `vehicles/research_jet_flaps.m`, and selected clean polar in `simulate_receiver_navigation.m` | Mass/inertia consistency, trim, thrust and energy balance; coefficients are provisional |
| Tanker loading or thrust | `vehicles/tanker_loading.m` and the arguments to `simulate_tanker_random` | Feasible initial trim, throttle saturation, speed tracking, and altitude |
| Start geometry and track | Registration origins in `simulation/score_shared_cruise.m`, scheduled East target in `simulate_tanker_random.m` | Shared NED separation and collision warning; coordinate changes must be applied consistently |
| Receiver altitude and closing schedule | `cfg.target_m`, `cfg.cruise_start_s`, and the 6,920–7,080 s speed pulse in `simulate_receiver_navigation.m` | Full independent flight, 120 s hold, relative velocity, and geometric event |
| Hose, basket, probe dimensions | `refueling/inspect_probe_replay.m`, `visualization/hose_drogue_geometry.m`, `refueling/probe_contact.m` | Change the common geometry consistently, then rerun synthetic crossings and full event checks |
| Separation policy | `simulation/score_shared_cruise.m` and `simulation/assess_separation_hold.m` | Warning intervals and hold acceptance; a close approach currently triggers the 750 m warning |

For a new tanker/sensor seed pair, call `trailing_flight_test` after adding the project subfolders to the MATLAB path, or edit the `cases` matrix in `simulation/trailing_flight_test.m`. A new seed can produce a miss or failed hold, and the current fixed-clock schedule does not adjust to recover from one. The test's numerical reference assertions describe the included seed set and may need updating for a deliberately different scenario.

## Verification and limits

The Phase 25 test checks synthetic mouth entry, cone touch, throat crossing, and miss cases. It also checks flight-state bounds, NED velocity integration, force/work consistency, the continuous separation status, 120 s hold and fixed geometry under camera changes. These are mathematical and software checks. Native MATLAB run results should be recorded separately from the Python numerical references in `PHASE25.md`.

The aerodynamic polar, engine behavior, hose shape, probe location, and basket dimensions require physical validation before using the results as an aircraft performance or safety claim. No wake, flexible hose under load, full-airframe clearance, probe shaft collision, mechanical latch, or fuel transfer is modeled. Motion after first geometric contact is displayed only up to that event.
