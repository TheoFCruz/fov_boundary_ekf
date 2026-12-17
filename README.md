# Motion-Aware FOV Boundary Estimation

MATLAB testbed for estimating the observer-frame first-occlusion-boundary range
profile `B_t(theta)` from simulated range scans. The target is the current
boundary belief, its support, and its uncertainty—not observer or leader pose
estimation, occupancy, or a persistent map.

The foundation provides a deterministic moving-observer/moving-leader
simulation, ray-cast sensing with optional seeded range noise, a pass-through
boundary estimator, motion transport and covariance propagation, a boundary
EKF (`estimation.makeBoundaryEkf`), a belief-only CBF-QP baseline, and offline
replay. All four gradient sources of the methodology (oracle, latest reading,
filter, filter with the conservative free-space hypothesis) are implemented
(`scenarios.withGradientSource`); sparse rays and history-assisted
reconstruction (the roadmap's stage 3) are not.

## Quick start

```matlab
run('startup.m');
scenario = scenarios.movingPair();
scenario.Sensor.RangeNoiseStd = 0.05; % m; use zero for noiseless scans
scenario.Sensor.Seed = 17;
result = simulation.runScenario(scenario);

viz.plotSimulationSummary(result);
viz.animateSimulation(result, 'ShowRays', false, 'ShowHitPoints', true);
```

For the CBF-QP experiment, use `scenarios.controlTest()` or
`scenarios.boxInFrontOfWall()` (a compact occlusion scenario: a 0.2 m box in
front of a wall, 2 m FoV, leader at 0.1 m/s), `scenarios.clutteredField()`
(a leader exploring forward on an open path through a staggered field of
small posts with a 1 m FoV, which a static observer sees only 11% of the time),
or configure
`control.makeSignedDistanceCbfPolicy(config)` on a moving-pair scenario (see
`scripts/runMovingPair.m`). It requires MATLAB Optimization Toolbox
(`quadprog`) and is an experimental sampled-polygon baseline, not a safety
guarantee or controller redesign. `config.BoundaryPredictor` is required:
`boundary = predictor(belief, pose)` gives the world-frame visible polygon
from a queried pose, used for the barrier and its gradient. The baseline is
the oracle predictor

```matlab
oraclePredictor = @(belief, pose) fov.visibleBoundaryAt( ...
    pose, scenario.Observer.Fov, scenario.Obstacles, scenario.Sensor.NumRays);
```

built from the scenario's own obstacles outside the runner (the runner still
only passes policies the observation). Every fallback path (invalid geometry,
unusable gradient, zero control authority, QP failure) returns the reference
clipped to the input bounds, not a zero command.

The methodology's transport predictor, `estimation.predictBoundaryByTransport`,
is gradient source (ii) (the latest reading, no EKF): it transports the
belief mean to the queried pose (`estimation.transportBoundary`, below) and
builds the polygon from the predicted mean on every beam. Plug it into a
scenario or a script the same way as the oracle, as a closure over its params:

```matlab
params = estimation.defaultTransportParams();
transportPredictor = @(belief, pose) estimation.predictBoundaryByTransport( ...
    belief, pose, params);
scenario.Observer.Policy = control.makeSignedDistanceCbfPolicy( ...
    struct('BoundaryPredictor', transportPredictor));
```

`scripts/compareGradientSources.m` runs `scenarios.boxInFrontOfWall()` with
the oracle and with source (ii) and reports the measures of plan §8.2
(true-visibility fraction, QP status counts, median/90th-percentile angle to
the oracle gradient); see the dated note in `docs/IMPLEMENTATION_PLAN.md` for
measured numbers. `control.compareGradients(result, predictor,
referencePredictor, policyConfig)` is the reusable offline comparison behind
it.

`estimation.transportBoundary(belief, pose, params)` is the mean-only
transport core `predictBoundaryByTransport` wraps: it moves `belief.Mean` to
a hypothetical pose and resamples it onto the fixed beam grid
(`docs/metodologia.pdf` §1.2, eqs. 1-2 and 7-11), labelling each beam
blend/overlap/edge/disoccluded/no-return/new and recording each beam's
provenance (`FromIndex`, `FromWeight`). `scenarios.openRoom()` (plan
scenario S1) and `scenarios.boxInFrontOfWall()` (edges, overlap, disocclusion)
exercise it; see `scripts/checkTransport.m` and `viz.plotTransportCheck`.
`estimation.transport.propagateCovariance(belief, prediction, params)` uses
that provenance to build `Sigma_bar = F*Sigma*F' + Q` (eqs. 3-6, 11); only the
EKF's `Predict` step calls it, so `transportBoundary` and
`predictBoundaryByTransport` stay mean-only.

### The boundary EKF and gradient sources (iii)/(iv)

`estimation.makeBoundaryEkf(params)` (methodology §1.3) is the full filter:
`Predict` transports the belief with the real observer motion (the same
`transportBoundary`/`propagateCovariance` core as source (ii)); `Correct`
gates each measured beam's normalised innovation against the chi-squared(1)
threshold (default confidence 0.99), re-initialises a beam that fails the
gate from its measurement instead of fusing it, and runs a joint Joseph-form
Kalman update on the rest. `params` takes every
`estimation.defaultTransportParams()` field plus `MeasurementNoiseStd` (the
sensor's `RangeNoiseStd`; floored at 1 mm inside the filter) and an optional
`GateConfidence`. `metrics.filterConsistency(results)` reports NEES, NIS,
RMSE and gate-failure rate per beam label (`scripts/checkFilterConsistency.m`);
see the dated note in `docs/IMPLEMENTATION_PLAN.md` for measured numbers
(not tuned).

The easiest way to run gradient sources (iii) (the filter, eta = 0.5) and
(iv) (the filter, eta = 0, the conservative ablation) is
`scenarios.withGradientSource`:

```matlab
scenario = scenarios.boxInFrontOfWall();
scenario.Sensor.RangeNoiseStd = 0.01;
scenario.Sensor.Seed = 1;
scenario = scenarios.withGradientSource(scenario, "filter"); % or "filter-conservative"
result = simulation.runScenario(scenario);
```

which sets both `scenario.Estimator` and the CBF policy's
`BoundaryPredictor` consistently (and, for `"filter-conservative"`, forces
`FreeSpaceFraction = 0` in both places); `"oracle"` and `"latest"` select
sources (i) and (ii) the same way. `scripts/runBoxInFrontOfWall.m` and
`scripts/runClutteredField.m` each start with a settings block (source, range
noise, seed, gradient directions, prediction-model params) and then run,
summarize and replay that scenario.

## Structure

See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the simulation
workflow, where the oracle ray cast and CBF gradient are computed, the
swappable policy/estimator/boundary-source slots, and a per-file reference.

```text
+fov/          FOV models, obstacle validation, ray geometry, boundary conversion
  +internal/   Low-level geometry helpers
+sensing/      Measurement-only ray-cast scan adapter
+estimation/   Replaceable boundary-estimator lifecycle
  +transport/  Stages of the boundary transport (prediction model)
+simulation/   Scenario validation, kinematics, causal runner, and logs
+control/      Observer-policy callbacks and CBF-QP baseline
+metrics/      Sampled-polygon signed distance
+viz/          Summary, replay, diagnostics, and static frame export
+scenarios/    Reusable dynamic scenario factories
scripts/       Thin experiment entry points
tests/         MATLAB unit tests
```

## Experiment configuration

Start from `scenarios.movingPair()` and edit its plain-struct fields:

| Concern | Fields |
| --- | --- |
| Time | `scenario.Time.Start`, `Stop`, `Step` |
| Initial poses | `Observer.InitialPose`, `Leader.InitialPose` |
| FOV | `Observer.Fov = fov.FovSpec(maxRange, openingAngle)` |
| Body-frame references | `Observer.Reference`, `Leader.Reference` |
| Sensor | `Sensor.NumRays`, `RangeNoiseStd`, `Seed` |
| Estimator | `Estimator = estimation.makePassThroughEstimator()` |
| Policy | `Observer.Policy` |
| Replay | `Playback.Bounds`, `FrameRate`, `Speed` |

Angles are radians. World poses are `[x, y, yaw]`; held body-frame inputs are
`[vxBody, vyBody, omega]`. The runner uses synchronized zero-order-held forward
Euler: both agents step from the same pre-step snapshot.

## Scan, belief, and causal contracts

`sensing.raycastScan` produces first-return measurements on a sensor-relative
angular grid. `HasReturn=false` is censored range-cap information, not an
obstacle at maximum range. Positive `RangeNoiseStd` adds clipped Gaussian noise
only to actual returns, using the simulation-owned local `RandStream`; the
oracle ray cast remains noiseless and MATLAB's global RNG is unchanged.

The pass-through belief has `Mean = scan.Ranges`, exactly-zero sparse
`Covariance`, `IsSupported`, `HasReturn`, pose, and FOV metadata. It is a
plumbing placeholder, not an EKF or a confidence claim. Checkpoint 1 uses equal
scan and posterior angular grids.

For `K` input intervals, `simulation.runScenario` logs `K+1` synchronized poses,
scans, and beliefs plus `K` applied inputs. At each sample, the policy uses the
current posterior; after both agents advance, the estimator receives completed
observer motion through `Predict` before the next scan goes to `Correct`.
Estimators and policies do not receive obstacle polygons, raw casts, future
inputs, or complete logs.

## Results

`scripts/generateResults.m` runs the four gradient sources on
`boxInFrontOfWall`, and the oracle and EKF on `clutteredField` (a validation),
over three noise seeds (σ_r = 0.1 m), and writes `results/` (ignored by Git).
`scenariosToRun` reruns only some scenarios and keeps the others' rows. It
writes `runs.csv` (one row per run) and saves every run as
`<scenario>/runs/<source>_seed<k>.mat` (about 1 GB in all), then calls
`scripts/plotResults.m`, which writes the tables and figures from those files
without simulating; rerun it alone (about a minute) to change only the
output:

- `results.csv` and a LaTeX (`booktabs`) `results.tex`: mean ± std over the
  seeds per scenario and source, including the true barrier (the leader's
  distance inside the noiseless visible set minus the margin), path length
  and time per step; the `.tex` is a Portuguese, decimal-comma tabular for a
  two-column `table*`;
- per scenario, from the first seed: each source's summary and QP figures,
  and the paper figures (Portuguese text, exported at their printed size in
  the IEEE two-column layout so they are included at `\columnwidth` or
  `\textwidth` unscaled): side-by-side frames with the true visible polygon,
  and `barrier_inputs` (the policy's and the true h; box: sources ii and iii;
  cluttered: iii, with the inputs), as vector PDF and PNG;
- for the cluttered field, the FoV-estimation results of the EKF:
  `estimation.tex` (per predicted beam type, pooled over the seeds: share of
  beams, prediction and corrected RMSE, NIS, NEES, gate re-initialisations)
  and `profile` (range against beam angle at the sample with the most
  disoccluded and newly explored beams).

A complete `generateResults` run takes about 20 minutes.

## Replay and diagnostics

`simulation.runScenario` is headless and deterministic. It returns `Config`,
`Time`, poses, inputs, `Scans`, `Beliefs`, `RawCasts`, `PolicyDiagnostics`, and
sampled-polygon diagnostics in `Metrics`, including the oracle true-visibility
scoring field `Metrics.TrueVisible` (line-of-sight against the scenario's
actual obstacles; not a filter or controller input). Replay consumes completed logs only;
frame rate and speed affect display samples, never simulation state. It always
includes the final frame.

```matlab
viz.plotSimulationSummary(result);
viz.animateSimulation(result, 'ShowRays', true, 'ShowHitPoints', false);
viz.plotControlDiagnostics(result);
manifest = viz.saveSimulationFrames(result, ...
    'FrameIndices', [1, 25, 50], 'Resolution', 150);
```

`viz.saveSimulationFrames` exports selected logged samples to ignored
`frames/` PNG directories. It does not advance the simulation, resample noise,
or mutate the completed result.

## Sampled-polygon signed distance

`metrics.signedEuclideanDistance` remains the computational primitive used by
the simulation diagnostics and CBF baseline. It is negative inside a valid
sampled polygon, positive outside, and zero on its boundary. Unsupported,
degenerate, or self-intersecting constructed boundaries remain invalid rather
than being repaired into fabricated visibility.

The oracle `VisibleBoundary` from `fov.castRays` (and `fov.boundaryFromRanges`
when given its optional depth-jump flags) no longer bridges a depth
discontinuity with a diagonal chord into the occluded shadow; it inserts a
single conservative step vertex at the nearer range along the farther ray's
direction instead. Belief polygons are unaffected — they are still built
without jump flags, since segmentation is future work. `fov.isPointVisible`
is a true line-of-sight oracle (range, aperture, and edge occlusion) used only
for `simulation.runScenario`'s `Metrics.TrueVisible` scoring field; it is
evaluation/metrics data, not a filter or controller input.

Static Cartesian field sampling, contour rendering, static scenario plotting,
and the interactive heading explorer have been retired. They are not supported
workflows for this boundary-estimation project.

## Roadmap and limitations

The [semester roadmap](docs/probabilistic_fov_project_roadmap.pdf)
orders the remaining work as segmentation/no-return handling, deterministic
within-segment motion transport, EKF covariance and reset/forgetting behavior,
then sparse-ray reconstruction and an existing-controller demonstration.

Do not infer true-FoV, intersample visibility, collision, base-link, or safety
guarantees from the current sampled-polygon diagnostics or controller baseline.
There is no SLAM, occupancy grid, persistent map, hidden-surface model, or scan
archive.

## Verification status

The full suite (`runtests('tests')`) passed 70/70 on 2026-11-12, after the
vectorized ray cast and self-intersection check (the follow-up ray-cast
cleanup was rerun only with `TestRayCasting` and `TestMetrics`, and the
boundary-predictor change only with `TestControl`, `TestRayCasting` and
`TestSimulation`), and before
that on 2026-10-27 after the
oracle-boundary simulation/control cleanup (depth-jump step construction,
`fov.isPointVisible`, the oracle `BoundarySource` seam, least-squares
gradients, and the clipped-nominal fallback — see
`docs/SIMULATION_CONTROL_AUDIT.md`). Desktop graphics replay of
`scenarios.movingPair()` and `scenarios.boxInFrontOfWall()` remains unrun;
headless verification cannot confirm rendering.

The standard full-suite command, when verification is desired, is:

```matlab
run('startup.m');
results = runtests('tests');
table(results)
```
