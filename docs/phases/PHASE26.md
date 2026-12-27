# Phase 26 | Cooperative tracking

From the repository root, run the following once per MATLAB session to enable the study launchers and helper functions. Generated reports go to `results/`.

```matlab
addpath('src')
aar_paths
```

Run `main_phase26`. The flight is computed
first, then the summary is printed and the replay starts automatically.
Inputs and flight calculations are unchanged. The uploaded file defaults
to 1,000 m, 90 degrees, seed 14001. Each new main run recomputes the flight.

## Diagnose or replay an existing run

If study26 is in your workspace, you can skip the long calculation.

```matlab
[figure26,diagnosis26] = replay26(study26);
```

The diagnostic checks both initial meshes, their position inside the axes,
the actual graphics objects, the MATLAB renderer when available and whether
the timer moves beyond frame 1. These checks cannot see pixels on your screen.
The automatic mode tries the native viewer first, with an HTML fallback on a
viewer error, an empty reported renderer device or no frame advance in two
seconds. A manual pause during the check can trigger that last condition.
If the controls show up but the plot stays blank, use the following.

```matlab
file26 = phase26_browser(study26);
```

Open the saved HTML file in a browser. If MATLAB Online does not open it,
download the file from MATLAB Drive and open it locally. It embeds your
recorded flight positions and attitudes at the original sample rate. It uses
a separate Canvas display with enlarged aircraft and no native MATLAB graphics.
The grid follows the camera center. This simplified viewer omits hose geometry
and the native plot window. No external scripts or uploads are needed.

To run this mode every time set viewer26 to 'browser' in main_phase26.
Choose 'matlab' to keep the native viewer open for inspection. The original
Phase 25 viewer remains unchanged. A blank MATLAB Online axes area in Chrome
on macOS is consistent with a WebGL or graphics acceleration problem.
See https://www.mathworks.com/matlabcentral/answers/2183449 for troubleshooting.
Save your work before restarting a browser.

## Short launch test

```matlab
short26 = run_phase26(1000,90,14001,'straight',60);
[shortFig,shortInfo] = replay26(short26,'matlab');
disp(shortInfo)
```

A 60-second test ends with a timeout by design because the hold alone requires
120 seconds. It is only a renderer and playback check.

## Choose a start

Edit the first settings in `studies/main_phase26.m` or use the headless function.

```matlab
s = run_phase26(4500,270,14001,'straight');
disp(s.summary)
plot_tracking26(s);
show_shared_replay(s.scene,false,'on',1);
```

- Altitude is in metres above sea level, 50 through 9,100 inclusive. These
  experimental bounds leave space for measurement noise and a small transient
  within the inherited atmosphere and 9,144 m receiver limit. No ground roll.
- Heading is in degrees clockwise from north. Any finite heading wraps to
  [0,360). The trimmed receiver is initialized at this yaw, with zero bank
  and sideslip. The initial speed is 110 m/s with clean wings so the same
  airspeed can be trimmed across the starting heights. The Phase 25 low-speed
  flap sequence remains in its own entry point.
- The receiver starts 2,500 m south and 1,000 m east of the tanker's initial
  position. Both logs use the same NED origin throughout integration and replay.
- For random starts, set `start26 = 'random'` and change `seed26` to a new
  positive integer below 2^32. The two uniform draws are reproducible. The
  same seed also sets receiver sensor noise. Use custom mode to vary one
  input while holding the rest constant.
- `'straight'` translates the 217,000 kg tanker's level trim state north at
  300 knots (154.333 m/s) and 9,000 m. This analytic path is the default.
  `'flight18'` regenerates the unchanged Phase 25 tanker using seed 18, with
  small changes for the first hour followed by its assigned track. It can
  take longer to compute and is limited to 7,200 s.
- A fifth argument limits run length in whole seconds. Straight runs default
  to 14,400 s. A timeout retains the trajectory and errors. Aircraft speed,
  altitude and attitude limits still apply. Model violations raise an error.

## What changed

At 5 Hz, the receiver reads one ideal cooperative tanker packet containing
current NED position and velocity. It uses its own filtered navigation state
with calibrated biases, measurement noise and a two-second ownship outage at
300 s. Attitude and body rates are still ideal. The tanker receives no
receiver information. Only the current packet enters `tracking_command26`.

The desired station moves with the tanker's horizontal velocity direction,
1,500 m aft and 100 m below the tanker. At zero station error the velocity
request matches the straight tanker's velocity. Forward and lateral station
errors adjust the velocity request. The existing turn and climb loops turn
the resulting course, speed and height into bank, pitch, yaw, throttle and
body-rate commands. A nearly reciprocal initial course uses a deterministic
right turn to avoid changing direction with sensor noise. The receiver uses
the original 12-state dynamics, provisional Phase 25 clean polar and two
RK4 steps per update. There is no timed closing pulse or state repositioning.

The 156 m/s command cap leaves 1.667 m/s nominal closing speed on a matching
heading. A 1 km gap alone then takes about 10 minutes to recover. The
156.464 m/s aircraft limit is checked independently. Long runs assume no fuel
depletion, still air and a flat NED frame. They do not establish endurance,
real aircraft performance or safe operational spacing.

## Read the result

A hold requires 120 consecutive seconds with 3D station error at most 15 m,
absolute range error at most 5 m, vertical error at most 2 m and relative
speed at most 0.2 m/s. The bottom-right plot divides each error by its
limit. All four traces must stay at or below 1. The score uses simulated
truth independently of the estimated state used for control. The run stops
on a whole second after satisfying the hold or at the time limit. A caution
or warning anywhere in the run prevents a pass. The existing 1,000 m and
750 m thresholds are checked on piecewise-linear segments between samples.

`s.history` contains tracking errors, `s.windows` lists uninterrupted holds,
and `s.receiver.history` records commands and flight states. The old replay
may draw the hose as a visual reference. No contact or coupling is evaluated.
The ideal time-synchronized broadcasts omit latency, packet loss, wind and
tanker measurement error. There is no future-flight lookup or maneuver
predictor. These runs do not validate arbitrary maneuvering tankers.

## Verification

```matlab
run(fullfile('tests','test_phase26_tracking.m'))  % short smoke and causality checks
s = run_phase26(); disp(s.summary)                % full default, no graphics
run(fullfile('tests','test_phase26_matrix.m'))    % long 40-case MATLAB suite
```

The short test changes a later packet and checks identical state history up
to that sample and a different response afterward. It also checks input
wrapping, a forced timeout, frame registration, turn response and independence
of the tanker. The full suite stores the results in `matrix26`. StopDelta_s
compares whole-second stop times with an independent numerical reference.

The supplied CSV is from a separate C++ translation of the straight-flight
equations with Python-generated noise and a per-axis covariance update.
It reports sampled minimum range and the stop time including the hold.
Its 40 selected runs reached the hold criterion. Exact agreement of random
variates, event times or arithmetic with MATLAB is unverified. No native MATLAB
run, graphics check or Flight 18 tracking result is claimed. Flight 18 can
time out, especially after a large initial turn. The grid varies noise seed
along with starting conditions and is not a probability estimate.
