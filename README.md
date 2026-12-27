# Aerial Refueling Rendezvous Simulation

A MATLAB guidance, navigation and control project that models a jet receiver approaching a tanker in three dimensions. The receiver starts at a user-selected altitude, heading, airspeed and offset. It uses a six-degree-of-freedom flight model and feedback control to climb, turn and hold a moving station **1,500 m behind and 100 m below the tanker**.

The central question is whether the receiver can tell when it has held station for two minutes. In 19 full simulation runs, the aircraft met the hold criteria every time. **The onboard state estimates never confirmed a continuous 120-second hold in those same logs.** Relative-speed error explains most of the disagreement.

[Flight replay](docs/reports/Eastbound_Replay.html) · [Interactive validation report](docs/reports/Navigation34.html) · [Mission setup](docs/phases/PHASE33.md) · [Validation methods](docs/phases/PHASE34.md)

Download the HTML files and open them locally to explore the recorded results without MATLAB.

## Run a flight

Clone or extract the project and set MATLAB's Current Folder to the repository root. Keep the folder structure intact. The launchers add the required model and visualization folders to the MATLAB path.

1. Run `main_phase33` to open the mission editor.
2. Select **Load JSON** and choose [QuickCheck.json](scenarios/QuickCheck.json) for a short station-keeping test or [Eastbound.json](scenarios/Eastbound.json) for a climb and turn.
3. Select **Run flight**. The editor saves the flight as `study33`. If the native replay appears blank, select **Browser** and **Replay last**.
4. Run `main_phase34` to evaluate that flight and export an interactive report. With no completed `study33` in the workspace, the script runs the [default scenario](scenarios/Default.json).

For a repeatable run without opening the editor or replay window, use the following commands.

```matlab
addpath('src')
aar_paths
study33 = run_phase33(fullfile('scenarios','Eastbound.json'));
nav34 = run_phase34(study33);
disp(study33.summary)
disp(nav34.summary)
disp(nav34.holdStatus)
```

The MATLAB workflow uses the supplied source files and scenario data. Python, NumPy and SciPy are optional for the separate tanker forecast checks in [validation](validation/).

## Repository layout

Use [main_phase33.m](main_phase33.m) for mission setup and [main_phase34.m](main_phase34.m) for navigation validation. Both resolve paths from their own location. No permanent MATLAB path changes are needed.

| Folder | Contents |
| --- | --- |
| [src/mission](src/mission/) | Mission editor, defaults, JSON handling, randomization and input validation |
| [src/runners](src/runners/) | Simulation and study functions |
| [src/analysis](src/analysis/) | Performance envelope and navigation validation matrix |
| [src/reports](src/reports/) | HTML export functions and templates |
| [src/visualization](src/visualization/) | MATLAB replay, aircraft geometry and plots |
| [src](src/) | Control, navigation, dynamics, atmosphere, vehicles, simulation, refueling and utilities |
| [scenarios](scenarios/) | Editable JSON missions |
| [studies](studies/) | Earlier launchers for Phases 25, 26, 28, 29 and 32 |
| [tests](tests/) and [validation](validation/) | Regression tests, numerical reference tables and independent checks |
| [docs](docs/) | Phase notes, figures and self-contained HTML examples |

For example, run `run(fullfile('studies','main_phase28.m'))` from the repository root to compare climb strategies. New plots and browser exports go into `results/`, which Git ignores. The saved examples in `docs/reports/` stay unchanged.

## Flight model and control loop

The mission editor sets a straight, level tanker track. The receiver gets the tanker's current position and velocity in a shared North-East-Down frame. It computes its own course, speed and altitude commands at 5 Hz without a scripted receiver route.

| Component | Implementation |
| --- | --- |
| Flight dynamics | [Rigid-body equations](src/dynamics/aircraft6DOF.m), aerodynamic forces, atmospheric density, thrust lapse and two 0.1 s Runge–Kutta integration steps per command |
| Navigation | [Six-state Kalman filter](src/navigation/receiver_navigation_step.m) for position and velocity, sensor bias calibration and prediction through missing measurements |
| Guidance | [Moving station reference](src/control/tracking_command26.m) and an [adaptive climb limit](src/control/energy_limit28.m) that considers remaining altitude, horizontal gap and available power |
| Mission setup | [MATLAB editor](src/mission/mission_setup33.m) with trim checks, seeded random starts, JSON scenarios and replay controls |
| Validation | [Independent measurement replay](src/navigation/validate_navigation34.m), station checks and [separation monitoring](src/simulation/analyze_ned_separation.m) |

The default receiver starts at 100 m, heading 340°. The tanker flies north at 9,000 m and 154.33 m/s. The receiver's 156 m/s command ceiling leaves about 1.67 m/s of closing speed after alignment. In the [climb comparison](docs/phases/PHASE28.md), adaptive climb reduced time through the end of the hold from 3,163 s to 2,188 s for this start. On the 40-case grid, it shortened six runs and matched the other 34.

## Navigation validation

The [20-case study](validation/reference/phase34.csv) includes three presets, 16 seeded starts and one deliberate 12-second timeout. The model logged 352,600 samples. The comparison below uses the 352,420 samples with valid measurements, so both columns cover the same times.

| 3D root mean square error | Calibrated measurements | Kalman estimates | Reduction |
| --- | ---: | ---: | ---: |
| Position | 5.203 m | 0.572 m | 89.0% |
| Velocity | 0.260 m/s | 0.182 m/s | 30.0% |

The station test requires position error within 15 m, vertical error within 2 m, range error within 5 m and relative speed at or below 0.20 m/s. All four conditions must hold for 601 consecutive samples at 5 Hz. A separate separation alert also prevents a flight from passing.

![Relative speed during the default 120-second hold. The estimated speed exceeded 0.20 m/s at 59 samples while the simulated speed stayed below it.](docs/hold-validation.png)

In the default flight, the simulated aircraft held station for 120 seconds. The longest uninterrupted interval confirmed by the receiver estimate was 10 seconds. Across all full flights, the relative-speed check contributed to 1,348 of the 1,399 rejected samples that met the true limits. Several checks can fail on the same sample.

The simulation ends shortly after the truth-based hold succeeds. The logs cannot establish how long confirmation would take if the flight continued. The [validation report](docs/phases/PHASE34.md) explains the outage tests, error definitions and limitations.

## Tests and evidence

Run these checks from the project root. The matrix test repeats all 20 flights and can take considerably longer than the short tests.

```matlab
addpath(fullfile(pwd,'tests'))
test_layout
test_phase33
test_phase34
results34 = test_phase34_matrix();  % optional full regression
```

The reported Phase 34 results come from independent numerical integration in C++ and scoring in Python. The repository includes [reference tables](validation/reference/) and MATLAB regression tests. The MATLAB files passed static syntax checks. Native execution of the complete Phase 34 suite remains unverified.

## Project history and scope

| Study | What it covers |
| --- | --- |
| [Phase 25](docs/phases/PHASE25.md) | Scheduled trailing flight and geometric probe-to-basket checks |
| [Phase 26](docs/phases/PHASE26.md) | Active tracking of a moving station |
| [Phases 27–28](docs/phases/PHASE28.md) | Receiver performance envelope and climb strategy |
| [Phases 29–32](docs/phases/PHASE32.md) | Offline tanker forecasts, turns, uncertainty, communications delay and outages |
| [Phase 33](docs/phases/PHASE33.md) | Configurable flight scenarios and replay |
| [Phase 34](docs/phases/PHASE34.md) | Receiver navigation accuracy and independent hold verification |

The current flight controller uses an exact cooperative tanker broadcast. The forecast experiments run separately. Mechanical coupling and fuel transfer remain outside the current simulation. The next validation question is how to reduce relative-speed estimation error while preserving the existing hold criteria.
