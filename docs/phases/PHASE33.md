# Phase 33 | Mission setup

Use the repository root as MATLAB's Current Folder. The two main scripts set up their own paths. For direct function calls in a fresh session, run `addpath('src')` followed by `aar_paths`. Generated reports go to `results/`.

Extract the entire folder. Set MATLAB's Current Folder to the directory containing `main_phase33.m`. Enter `main_phase33` in the Command Window. The editor waits for **Run flight**. For a fast check, choose **Load JSON**, open **QuickCheck.json** in the scenarios folder and run it. The receiver starts on station and the clock still has to register a two-minute hold.

## Editor

- Set both aircraft's altitude, true heading clockwise from north and true airspeed. Commit a value with Enter or Tab. The map and trim checks update after each edit. The tanker flies straight and level at the selected conditions for the whole run.
- Enter along-track and lateral offsets in metres relative to the tanker. Positive along-track means behind. Negative means ahead. Positive lateral means to the tanker's right. For an eastbound tanker, behind is west and right is south. The preview also shows the receiver's north/east coordinates and total horizontal distance.
- **Receiver** randomizes the receiver and offsets while preserving tanker settings. **Both aircraft** also draws a new straight tanker path. Select **New seed** or edit the seed before drawing again to get different inputs. The same seed reproduces the same draw. The simulation uses its own seeded navigation stream.
- **Save JSON** stores the actual numbers, seed, time limit, viewer and speed. **Load JSON** restores them without drawing again. **Reset** restores the Phase 28 adaptive example. The previous completed result remains available through **Replay last**.
- **Run flight** simulates one adaptive flight with a cancellable progress dialog. Its percentage is elapsed simulation time divided by the time limit. Success can occur before 100%. **Stop** discards the unfinished flight. A successful hold, timeout or separation alert produces a result in the MATLAB variable `study33`. An invalid flight or cancellation leaves the last completed result intact.
- **Automatic** attempts the original MATLAB viewer and falls back to HTML if its diagnostic detects a failure. Choose **Browser** if MATLAB shows only controls and numbers. If using MATLAB Online, download the HTML file indicated in the Command Window and open it locally. **Off** skips automatic replay. **Replay last** uses the current speed and viewer without recalculating the flight. When Off is selected, this explicit button uses Automatic.

## Examples

| Scenario | Tanker | Receiver | Independent hold completion |
|---|---|---|---:|
| QuickCheck | 7,900 m, 225°, 151 m/s | 7,800 m, 225°, 151 m/s | 120.0 s |
| Eastbound | 8,100 m, 90°, 150 m/s | 4,500 m, 70°, 123 m/s | 1,000.8 s |
| Default | 9,000 m, 0°, 154.33 m/s | 100 m, 340°, 110 m/s | 2,188.0 s |

Open [Eastbound_Replay.html](../reports/Eastbound_Replay.html) for a standalone demonstration of the independent simulation. It starts at 30x. The replay ends on the first whole second after the hold completes.

## Input limits and interpretation

The tanker altitude range of 150–9,244 m puts the target 100 m below it within the modeled receiver altitude domain. The tanker speed range of 140–156 m/s follows the horizontal controller's command range. At 156 m/s there is no commanded overtake margin. A high tanker altitude combined with a low airspeed can fail trim. The initial receiver range is 50–9,100 m and 65–156 m/s, subject to the aerodynamic and thrust checks. The editor validates level trim at both starting states and the receiver station. Passing initial checks does not guarantee an eventual hold. Very low starts, wide turns and starts near the envelope can still trigger the model limits. Headings wrap to 0–360°. Use integer seeds 1–4,294,967,295 and a whole-second time limit of 1–14,400 s.

Random draws use a narrower range. The tanker draws 7,200–9,000 m and 150–154.5 m/s. The receiver draws 100–9,100 m and 100–140 m/s, 1,700–4,000 m aft and up to 2,000 m to either side. Both headings cover all 360 integer degrees. The random draw never uses a future tanker track.

The existing moving station is 1,500 m aft and 100 m below the tanker. The receiver must stay within 15 m of that point, within 2 m vertically, within 5 m of nominal range and within 0.2 m/s relative velocity for 120 continuous seconds. A separation alert prevents a pass. The original 1,000 m caution and 750 m warning checks remain enabled. This is a station-keeping study. The Phase 29–32 prediction experiments remain separate, and no hose contact is attempted.

## Without the editor

```matlab
m = defaults33();
m.seed = 14003;
m = random33(m,false);  % true also changes the tanker
m.viewer = 'off';
study33 = run_phase33(m);
disp(study33.summary)
replay33(study33,'browser',30)
```

```matlab
study33 = run_phase33(fullfile('scenarios','Eastbound.json'));
disp(study33.summary)
```

## Verification

The independent numerical comparison in tests/independent_reference33.csv covers the three examples, eight receiver draws and eight draws of both aircraft. All 19 reached the hold. One additional 12-second trial timed out as intended. The reference uses sampled range and records -1 for a missing hold. MATLAB checks separation between samples too and uses NaN for a missing hold. The independent calculation reproduces the original Phase 28 default completion time. The browser playback logic was tested with a canvas harness. The MATLAB source passed static syntax checks. This package's native editor and solver have not been executed in MATLAB here.

Optional MATLAB checks from the project folder follow.

```matlab
addpath(fullfile(pwd,'tests'))
test_phase33                 % validation, JSON, geometry, stop, timeout and quick hold
test_phase33_ui              % graphics-enabled MATLAB
results33 = test_phase33_matrix();  % optional long comparison of all 20 cases
```
