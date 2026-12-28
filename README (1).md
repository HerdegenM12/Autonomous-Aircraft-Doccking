# Aerial Refueling Rendezvous Simulation

A MATLAB guidance, navigation and control project that models a jet receiver approaching a tanker in three dimensions. The receiver starts at a user-selected altitude, heading, airspeed and offset. It uses a six-degree-of-freedom flight model and feedback control to climb, turn and hold a moving station **1,500 m behind and 100 m below the tanker**.

The central question is whether the receiver can tell when it has held station for two minutes. In 19 full simulation runs, the aircraft met the hold criteria every time. **The onboard state estimates never confirmed a continuous 120-second hold in those same logs.** Relative-speed error explains most of the disagreement.

[Flight replay](docs/reports/Eastbound_Replay.html) · [Interactive validation report](docs/reports/Navigation34.html) · [Mission setup](docs/phases/PHASE33.md) · [Navigation calculations](#navigation-calculations-and-error-correction) · [Validation methods](docs/phases/PHASE34.md)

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

## Navigation calculations and error correction

The receiver has to answer two questions at each update. Where is it relative to the moving station, and how closely does its velocity match the tanker's? A small position error can coexist with enough velocity error to interrupt a hold.

### 1. Remove the sensor offset

The [receiver simulation](src/simulation/receiver_track26.m) adds a fixed position bias of **8 m north, 6 m west and 4 m down** plus random measurement noise. Averaging more flight measurements would leave that fixed offset in place. Before flight, a [bias estimator](src/navigation/estimate_sensor_bias.m) uses 500 simulated calibration samples with known reference positions. It estimates the mean offset on each North-East-Down (NED) axis and subtracts it from each position fix.

$$
\mathbf p_{\mathrm{corrected}}=\mathbf p_{\mathrm{measured}}-\hat{\mathbf b}
$$

The measurement column in the validation table below already includes this correction. The percentages therefore quantify the additional improvement from filtering.

### 2. Estimate position and velocity between fixes

A [six-state Kalman filter](src/navigation/receiver_navigation_step.m) tracks three position and three velocity components. Every 0.2 s, it predicts the next position using the previous velocity. The minus sign in the superscript denotes the prediction before a new measurement arrives.

$$
\hat{\mathbf p}_k^-=\hat{\mathbf p}_{k-1}+\hat{\mathbf v}_{k-1}\Delta t,
\qquad \hat{\mathbf v}_k^-=\hat{\mathbf v}_{k-1}
$$

When a fix arrives, the filter compares the six measured values $\mathbf z_k$ with the predicted state $\hat{\mathbf x}_k^-$. The Kalman gain $K_k$ weights that difference using the predicted uncertainty $P_k^-$ and the measurement noise covariance $R$.

$$
K_k=P_k^-(P_k^-+R)^{-1},
\qquad \hat{\mathbf x}_k=\hat{\mathbf x}_k^-+K_k(\mathbf z_k-\hat{\mathbf x}_k^-)
$$

The [mission settings](src/runners/run_phase33.m) specify per-axis sensor standard deviations of 3 m and 0.15 m/s. The prediction allows for unmodeled acceleration by increasing uncertainty between fixes. During the two-second outage starting at 300 s, the filter skips ten corrections and continues predicting. Across the recorded outages, the largest 3D position error was **1.355 m**.

### 3. Turn the estimate into a course correction

[Guidance](src/control/tracking_command26.m) uses the tanker's current broadcast to place the station 1,500 m aft and 100 m below it. It projects the horizontal vector from the estimated receiver position to the station onto the tanker's forward and right axes. Dividing these signed distances by 60 s and 95 s gives the forward and lateral velocity corrections.

In the [default mission](scenarios/Default.json), the receiver starts 2,500 m aft and 1,000 m right of the tanker. Ignoring sensor noise, the station is 1,000 m ahead and 1,000 m left of the receiver. The forward correction requests an extra 16.67 m/s, so the forward command reaches its 156 m/s limit. The lateral correction is 10.53 m/s to the left. Guidance combines the components to set course and caps the resulting speed at 156 m/s. As the errors approach zero, the command converges to the tanker's velocity.

### 4. Check why the hold timer resets

[Phase 34](src/navigation/validate_navigation34.m) independently reconstructs the estimates from logged fixes, then applies the [station criteria](src/simulation/tracking_gate26.m) separately to the simulated and estimated states. Relative speed is the magnitude of the **velocity vector difference**, so two aircraft flying at the same speed on different headings can still fail this check.

$$
v_{\mathrm{rel}}=\lVert\mathbf v_{\mathrm{receiver}}-\mathbf v_{\mathrm{tanker}}\rVert_2
$$

At 2,068.2 s in the [default flight](docs/reports/Navigation34.html), simulated relative speed was **0.112 m/s** and estimated relative speed was **0.242 m/s**. Only the estimate exceeded the 0.20 m/s limit. That single sample reset the estimated hold timer despite a receiver position estimation error of just 0.69 m.

### Separate experiment — forecasting tanker motion

The [offline predictor](src/navigation/forecast_track29.m) projects the tanker's position forward using its estimated velocity and accounts for report delay. In the [30-second forecast tests](validation/reference/phase30.csv), filtering reduced straight-track position RMSE from 9.36 m to 4.16 m. On maneuvering Flight 18, RMSE rose from 64.56 m to 65.09 m. A constant-velocity forecast cannot anticipate a new turn. The live Phase 33 controller uses the current tanker broadcast.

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
