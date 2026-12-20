# AAR Phase 25 — trailing flight and probe geometry

This is the standalone Phase 25 MATLAB source package. It includes the 6-DOF flight models, navigation, separation scoring, geometry and interactive replay dependencies. Prior phase demonstrations and generated results are archived separately.

Open this folder as the MATLAB current folder, then run:

```matlab
main_phase25
```

For the full 15-case numerical test, run:

```matlab
run(fullfile('tests','test_phase25_trailing.m'))
```

The main script runs one repeatable flight and opens the replay at the first cone touch. See [PHASE25.md](PHASE25.md) for dimensions, test expectations and model limits. MATLAB execution has not been independently confirmed in this environment.
