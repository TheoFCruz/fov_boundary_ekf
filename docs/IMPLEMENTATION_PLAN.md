# Motion-Aware FOV Boundary Estimation Plan

This is the execution plan for the MATLAB first-boundary field-of-view (FoV)
testbed. The active target is the observer-frame first-occlusion-boundary range
profile `B_t(theta)`, together with its support and uncertainty—not observer or
leader estimation, occupancy, a persistent world map, or a controller
redesign research program. A narrowly scoped belief-derived controller
baseline is explicitly authorized in Milestone B only to exercise this
interface.

The repository contains the checkpoint-one plumbing and retains sampled-polygon
signed distance as a computational primitive. Milestone A's implementation is
now present: noisy measurements and the distinction between oracle, measurement,
and belief are visible before adding filtering. Milestone-A and Milestone-B
verification remain pending. Each checklist item is marked
`[x]` only when the described implementation exists **and** the relevant
verification has actually been run. An implemented but unverified item stays
unchecked with an honest note.

## 0. 2026-11-15 status note: visualization for results, process-noise scale

Visualization:
- `viz.plotSimulationSummary`: one legend entry for all obstacles (the
  cluttered field listed every post); no base marker; legend below the
  axes; the right panel now shows the barrier h over time with the
  intervals where the leader is truly hidden shaded, instead of the
  belief-polygon distance.
- `viz.animateSimulation`: the range panel has fixed limits (the whole
  aperture, 0 to 1.05 r_max), so it no longer rescales every frame. It also
  shows the leader's bearing and, for filter beliefs, markers on beams the
  prediction labelled edge, overlap, disoccluded or newly explored. The
  world panel drops the base and the leader heading arrow (the leader's yaw
  is always 0). Legends sit below the axes, and the covariance note is a
  subtitle.
- `viz.plotControlDiagnostics` keeps only the QP diagnostics (h, inputs,
  slack); the step-size figure was dropped.

Process noise: `scripts/checkFilterConsistency.m` adds a quick check that
scales q0, qv and qw by a common factor (scripted motion, no controller,
5 seeds). Mean NEES (overall / surface beams):

| Case | ×1 | ×0.3 | ×0.1 | ×0.03 | ×0.01 |
|---|---|---|---|---|---|
| openRoom, σ_r = 0.01 | 0.66 / 0.70 | 0.57 / 0.60 | 0.55 / 0.58 | 0.62 / 0.64 | 0.79 / 0.83 |
| openRoom, σ_r = 0.02 | 0.56 / 0.59 | 0.55 / 0.57 | 0.61 / 0.64 | 0.77 / 0.81 | 1.04 / 1.09 |
| box slide, σ_r = 0.01 | 0.33 / 0.72 | 0.30 / 0.64 | 0.31 / 0.65 | 0.37 / 0.79 | 0.50 / 1.07 |

The defaults are now ×0.01 (q0 = 1e-6 m², qv = 2.5e-5, qw = 4e-4): the
prototype's values were about 100× too large for dt = 0.025 s. The overall
NEES stays low because open beams are predicted and measured at exactly
r_max (error 0); the surface-beam value is the meaningful one. Not a full
tuning: the hypothesis variances (σ0, κ) are unchanged and the curve is not
monotone (gating interacts). With the smaller Q, consistent beams fail the
0.99 gate about 1% of the time, so the static-observer test now allows
gated beams (re-initialised to σ_r²). Source (iii) on `boxInFrontOfWall`
(noise 0.05) still keeps the leader visible 100% with no infeasible steps.

Superseded the same day: in closed loop the ×0.01 Q is over-confident
(surface NEES 1.4–3.7 at σ_r = 0.05, up to 10.4 at 0.1 in the cluttered
field, seed 1). The defaults are back to the prototype values (q0 = 1e-4 m²,
qv = 2.5e-3, qw = 0.04), which give 0.7–1.5 over σ_r = 0.05–0.2 on both
compact scenarios (margin 0.1, rate factor 6, seeds 1–3). Boundary RMSE barely
depends on Q.

`boxInFrontOfWall`'s wall face moved from x = 1.8 to 1.6, 0.2 m behind the
leader's path, so wall-range noise reaches the barrier. Latest reading (ii)
against EKF (iii), σ_r = 0.1, margin 0.1, rate factor 6, seeds 1–3: infeasible
steps 102 → 17 of 600, input change 6.8 → 2.1 /s, boundary RMSE 0.071 →
0.035 m; visibility 100% for both. With the wall at 1.8 the same settings
gave 3.7 → 1.7 infeasible steps. Results now use σ_r = 0.1 and margin 0.1 in
both scenarios (box run 18 s). The wall-position literals in `TestTransport`
were updated. The full suite passed 123/123 after the move, once
`TestSimulation`'s comparison-replay test placed its leader nearer the FoV
side edge: with the wall 0.2 m behind the leader, the nearest boundary at
t = 0 is the wall, so the oracle's pose gradient is exactly zero
("zero-control-authority") and no arrow is drawn.

`scripts/generateResults.m` (3 seeds, σ_r = 0.1, margin 0.1, R = 6W,
axes+diagonals), mean ± std. Box: (ii) 102 ± 11 infeasible steps of 720,
input change 5.69 /s, RMSE 0.075 m; (iii) 17 ± 4, 1.81 /s, 0.035 m, NEES
0.73; (iv) 30 ± 10, 2.25 /s, 0.035 m. Visibility 100% for every source. The
cluttered field is kept as a validation of (iii) against the oracle (both
100% visible; (iii) RMSE 0.017 m, NEES 1.05); its four-source comparison did
not separate the sources. R = 12W and 24W made the box inputs smoother but
were not adopted.

Results table extended (2026-11-16): `metrics.trueClearance` gives the
leader's distance inside the noiseless visible set, so `metrics.runSummary`
(now given the margin) also reports the minimum true h, the time with the
true h below −1 cm, and the observer path length; `generateResults` adds the
time per simulated step and writes a Portuguese 12-column `results.tex` for
a `table*`. Box, 3 seeds: time inside the margin 0.58 s for (ii) against
0.17 s for (iii); path length 4.96 m against 2.43 m (oracle 1.88 m); minimum
true h about −0.03 m for every source. New figure `barrier_inputs` (policy
and true h, inputs). In the cluttered field (seed 1) a post enters the FoV
at t ≈ 27.1 s as the leader takes its final leg: h dips to −0.056 m and
recovers by 27.7 s with a turn of up to 0.6 rad/s. `viz.animateComparison`
draws one legend below all panels. Full suite 124/124.

`scripts/generateResults.m` now only simulates: it writes `runs.csv` and
saves every complete run as `results/<scenario>/runs/<source>_seed<k>.mat`,
then calls the new `scripts/plotResults.m`, which writes the tables and
figures from the saved runs. Both have since been run: the box runs in one
pass, and the cluttered field alone with `scenariosToRun` (the first pass
was interrupted), keeping the box rows; `plotResults` then regenerated the
tables and the paper figures. The cluttered field was rerun once more after
the EKF started logging its prediction, for the per-beam-type estimation
table and the boundary-profile figure.

`scripts/runClutteredField.m` trims the leader's schedule to `stopTime`,
so runs shorter than the path are valid. Theo extended the cluttered
leader path (a final leg back to (3.8, 1.0); about 5.8 m at 0.21 m/s):
static observer TrueVisible 0.086, oracle CBF 1.000 with the constraint
active on 84% of steps and never infeasible.

## 0. 2026-11-15 status note: a more challenging cluttered field

`scenarios.clutteredField` was redesigned: the old version kept its seven
posts deliberately off the line of sight and barely activated the
controller. Now the leader walks an open, weaving path forward and never
returns, and 0.1 m posts sit on a staggered grid with 0.6 m spacing,
removed within 0.25 m of the leader's path and 0.5 m of the observer's
start. The observer keeps the zero nominal reference.

A first version with the usual 2 m FoV (leader starting 1 m ahead, 40 s)
was measured at three post spacings (noiseless, oracle CBF, single run):

| Post spacing | Posts | Static observer: TrueVisible | Oracle CBF: TrueVisible | Infeasible steps | CBF active |
|---|---|---|---|---|---|
| 0.60 m | 27 | 0.282 | 1.000 | 53 / 1600 | 61% |
| 0.50 m | 41 | 0.120 | 0.960 | 140 | 69% |
| 0.45 m | 53 | 0.270 | 0.766 | 575 | 44% |

The adopted version keeps 0.6 m spacing with a 1 m FoV and the leader
starting 0.5 m ahead. Run length sets the leader's speed; all lengths were
feasible for the oracle:

| Run length | Leader speed | Static: TrueVisible | Oracle: TrueVisible | Infeasible | CBF active | Min h | Median distance | Run time |
|---|---|---|---|---|---|---|---|---|
| **30 s (adopted)** | 0.165 m/s | 0.107 | 1.000 | 0 | 86% | −0.004 | 0.90 m | 66 s |
| 40 s | 0.121 m/s | 0.109 | 1.000 | 0 | 87% | −0.004 | 0.90 m | 90 s |
| 50 s | 0.096 m/s | 0.110 | 1.000 | 0 | 88% | −0.003 | 0.90 m | 119 s |
| 60 s | 0.079 m/s | 0.111 | 1.000 | 0 | 88% | −0.003 | 0.90 m | 139 s |

With the zero nominal the observer trails at its range limit (median
distance 0.90 m = range minus margin) and never turns: dh/dψ is zero unless
the nearest polygon feature is a sector side, so the binding constraint is
mostly the range arc, with posts secondary. A standoff-following nominal was
considered and declined. `viz.animateSimulation` now hides rays by default
(`ShowRays = false`).

A source (iii) run (noise 0.05 m, margin 0.15) failed at t = 26.25 s with a
singular innovation covariance. The observer had come within 0.14 m of a
post, a noisy return was clipped to 0 m, and a point at range 0 has no
bearing (atan2(0, 0)), so eq. 4's dφ/dµ = sin α/ρ divided by zero and Σ̄
became NaN. `estimation.transport.transportEndpoints` now treats ranges
below 1 mm as 1 mm, with a regression test in `TestTransport`. Not run yet
(left for Theo to test). The observer coming that close to a post also
reflects the absence of any collision barrier (plan §7.5). Not run yet: the other sources on the new field, the
full suite after this change.

## 0. 2026-11-14 status note: gradient samples along combined directions; configurable scripts

`control.barrierGradient` can also sample the observer along every pair of
axes at once ((x, y), (x, ψ), (y, ψ), all sign combinations), so moves that
only help in combination, such as translating and rotating together when
either alone barely changes h, register in the least-squares gradient. The
CBF policy's `GradientDirections` is now `"axes+diagonals"` by default
(36 observer samples per step instead of 12); `"axes"` keeps eq. 12 as
written. Measured on `boxInFrontOfWall`, noise 0.05 m, seed 1, 15 s,
R = 6W, single seed:

| Source | Directions | TrueVisible | Infeasible steps | Min h | Angle to oracle, median / 90th pct | Run time |
|---|---|---|---|---|---|---|
| (i) oracle | axes → axes+diagonals | 1.000 → 1.000 | 0 → 0 | −0.034 → −0.010 | — | 16 → 30 s |
| (ii) latest | axes → axes+diagonals | 1.000 → 1.000 | 3 → 1 | −0.029 → −0.032 | 21° / 140° → 11° / 140° | 20 → 39 s |
| (iii) filter | axes → axes+diagonals | 1.000 → 1.000 | 3 → 1 | −0.029 → −0.031 | 22° / 147° → 11° / 26° | 18 → 41 s |
| (iv) conservative | axes → axes+diagonals | 1.000 → 1.000 | 54 → 7 | −0.046 → −0.030 | 37° / 151° → 24° / 168° | 19 → 36 s |

The angles are computed with the same directions on both sides. Visually
the diagonals also smooth the motion enough that the rate penalty matters
less; R = 6W is kept. `boxInFrontOfWall` now runs 15 s. The per-scenario
scripts `runBoxInFrontOfWall.m` and `runClutteredField.m` start with a
settings block (source, noise, seed, run length, W, rate factor, γ, margin,
gradient directions and multiples, η, replay speed) and replace the
separate source-(iii)/(iv) scripts. `scenarios.withGradientSource` takes
optional policy settings that apply to every source alike. Full suite
121/121 (about 6 minutes headless; the closed-loop tests sample 3× more).

## 0. 2026-11-14 status note: gradient sources (iii)/(iv) closed loop (E3)

Added `scenarios.withGradientSource(scenario, source, params)`, which sets
both `scenario.Estimator` and a fresh `control.makeSignedDistanceCbfPolicy`
(only `BoundaryPredictor` set; every other policy setting, including the
rate penalty, stays default) consistently for one of the four sources:
`"oracle"` (i), `"latest"` (ii), `"filter"` (iii, the boundary EKF, η = 0.5),
`"filter-conservative"` (iv, the same with `FreeSpaceFraction = 0` forced in
**both** the filter and the predictor closure). Scripts
for (iii) and (iv) were later folded into the configurable
`scripts/runBoxInFrontOfWall.m` (see the gradient-directions note).
`tests/TestControl.m` checks closed-loop determinism for both and a direct
behavioural check that `"filter-conservative"` uses η = 0 in the estimator's
own `Predict` and in the predictor's `transportBoundary` call (a known
disocclusion gives the conservative seen-free-limit mean, strictly below the
η = 0.5 case, in both places).

Measured (not tuned) on `boxInFrontOfWall`, `RangeNoiseStd = 0.01`,
`Sensor.Seed = 1`, oracle-boundary CBF-QP closed loop, 480 steps:

| Source | Run time (s) | TrueVisible | Status counts | Infeasible steps (`relaxed-with-slack`) | min h |
|---|---|---|---|---|---|
| (i) oracle | 11.1 | 1.000 | cbf-corrected=343, nominal-feasible=137 | 0 | -0.0304 |
| (ii) latest | 13.1 | 1.000 | cbf-corrected=206, nominal-feasible=271, relaxed-with-slack=3 | 3 | -0.0260 |
| (iii) filter | 14.6 | 1.000 | cbf-corrected=213, nominal-feasible=266, relaxed-with-slack=1 | 1 | -0.0257 |
| (iv) filter-conservative | 15.1 | 1.000 | cbf-corrected=167, nominal-feasible=280, relaxed-with-slack=33 | 33 | -0.0411 |

"Infeasible steps" are steps where no bounded input meets the CBF
constraint. The numeric slack is positive on many more steps, but that is
the soft O(1/λ) slack of decision C3, not infeasibility. "min h" is the
minimum `BarrierValue` (the policy's own estimated barrier).
`control.compareGradients` against
the oracle built from each run's own config (offline, decision D7):

| Source | Median angle to oracle (deg) | 90th pct (deg) |
|---|---|---|
| (iii) filter | 19.8 | 147.1 |
| (iv) filter-conservative | 35.3 | 107.5 |

All four sources kept the leader fully visible (`TrueVisible` = 1.000) on
this run. Source (iv) (η = 0) needs slack far more often (33 steps vs 0-3)
and agrees with the oracle less in the median (35° vs 20°). That is
consistent with the conservative hypothesis predicting no free space behind
the box, so moving sideways seems to help less. The wide 90th percentiles
were not re-examined here; for source (ii) they were traced to the leader at
the box corner near the sector edge (methodology notes D5). Single seed;
not a multi-seed comparison. Full suite
117/117 before this change; see the AGENTS.md verification sentence for the
count after.

## 0. 2026-11-14 status note: boundary EKF and consistency (E1, E2)

Implemented `estimation.makeBoundaryEkf(params)` (methodology §1.3): `Predict`
reuses `estimation.transportBoundary` / `estimation.transport.
propagateCovariance` with the real observer motion (the same core as
gradient source (ii)); `Correct` gates each measured beam's normalised
innovation `(z_i - mu_bar_i)^2/(Sigma_bar_ii + sigma_r^2)` against the
chi-squared(1) threshold at confidence 0.99 (6.6349, via
`(sqrt(2)*erfinv(p))^2`, no Statistics Toolbox), re-initialises a gated beam
(mean `z_i`, variance `sigma_r^2`, zero cross-covariance) ahead of a joint
Joseph-form update on the rest, and clamps the mean to `[0, MaxRange]`.
`sigma_r = max(RangeNoiseStd, 1e-3)` (a 1 mm floor, inside the filter only);
no-return beams use the same `z = MaxRange`, `sigma_r^2` pseudo-measurement
as returns. `tests/TestFilter.m` (new) checks first-scan initialization and
the noise floor, gating vs. fusion, Joseph-form symmetry/PSD over a long
closed-loop run, a full `runScenario` pass with determinism, and the plan's
stage-1 static-observer scalar variance recursion to 1e-12 relative. Full
suite 116/116.

Added `metrics.filterConsistency` (plan §8.1): per-beam RMSE, mean NEES,
mean NIS and gate-failure rate, grouped by `belief.Labels` and overall, over
samples `k >= 2` of one result or several (seeds pooled), scored against
`RawCasts{k}.Distances`; plus the first-measurement NIS on disoccluded/new
beams (the eta-calibration check) and the `StepRatio` max/exceed-fraction.
`scripts/checkFilterConsistency.m` runs it over 10 seeds for `openRoom`
(its own scripted rotate-then-translate reference, `RangeNoiseStd` 0.01 and
0.02) and `boxInFrontOfWall` with a scripted sideways-slide reference
(`RangeNoiseStd` 0.01, no controller, so disocclusions happen on a fixed
schedule). Measured (10 seeds each; **not tuned**, Q tuning is a later
step):

| Case | Label | Count | RMSE (m) | Mean NEES | Mean NIS | Gate rate |
|---|---|---|---|---|---|---|
| openRoom, 0.01 | blend | 238360 | 0.0064 | 0.693 | 0.541 | 0.00043 |
| openRoom, 0.01 | edge | 5240 | 0.0063 | 0.532 | 0.817 | 0 |
| openRoom, 0.01 | no-return | 14000 | 0.0002 | 0.0008 | 0.0010 | 0 |
| openRoom, 0.01 | new | 1600 | 0.0104 | 1.084 | 0.0006 | 0 |
| openRoom, 0.01 | **overall** | 259200 | 0.0063 | 0.655 | 0.514 | 0.00043 |
| openRoom, 0.02 | blend | 238360 | 0.0095 | 0.579 | 0.771 | 0.00357 |
| openRoom, 0.02 | edge | 5240 | 0.0120 | 0.690 | 0.581 | 0.00019 |
| openRoom, 0.02 | no-return | 14000 | 0.0001 | 0.0003 | 0.0014 | 0 |
| openRoom, 0.02 | new | 1600 | 0.0208 | 1.083 | 0.0024 | 0 |
| openRoom, 0.02 | **overall** | 259200 | 0.0094 | 0.554 | 0.721 | 0.00329 |
| box slide, 0.01 | blend | 176640 | 0.0066 | 0.711 | 0.552 | 0.00046 |
| box slide, 0.01 | edge | 17070 | 0.0080 | 0.672 | 1.178 | 0 |
| box slide, 0.01 | no-return | 190290 | 0 | 0 | 0 | 0 |
| box slide, 0.01 | new | 4800 | 0 | 0 | 0 | 0 |
| box slide, 0.01 | **overall** | 388800 | 0.0047 | 0.353 | 0.302 | 0.00022 |

First-measurement (eta-calibration) NIS: 0.001 / 0.002 / 0.000 for the three
cases (not 1, but the sample is almost entirely `openRoom`'s "new" beams at
the FoV's side edges, not disocclusions behind an occluder; `boxInFrontOfWall`
never reaches a first disocclusion measurement in this 10-seed slide).
`StepRatio` stayed well under the plan's ~1 substep threshold in every case
(max 0.229 / 0.229 / 0.119, 0% of steps > 1).

Reading the numbers (not acted on; Q tuning is later, stage 6): `blend` and
`edge` are mildly **under-confident** (NEES, NIS below 1: the filter's own Q
is a bit larger than the actual error), consistent with the low gate-failure
rates (noticeably below the 1% nominal false-alarm rate at 0.99 confidence).
`new` beams are close to the NEES target (1.08/1.08) but their NIS is far
below 1 (~0.0006-0.0024): the *prior* variance is well calibrated against
truth, but on these scenarios the measurement noise so dominates the much
larger `new`-beam variance that the innovation covariance over-estimates the
actual spread — i.e. `new` beams are measured essentially immediately and
rarely disagree with their large prior. `no-return` beams are **exactly or
near-exactly** zero RMSE/NEES/NIS: a no-return prediction is always exactly
`MaxRange` (zero `F` row) and the measurement is always exactly `MaxRange`
too (no noise is added to censored returns, `sensing.raycastScan`), so the
innovation is deterministically zero — the `sigma_r^2` pseudo-measurement
variance is far larger than warranted for this beam type, a candidate for a
smaller or zero variance if revisited later (decision: kept as specified for
E1/E2; not changed here).

## 0. 2026-11-14 status note: smaller time step instead of substepping

The transport linearization assumes per-step motion below about one beam
(‖Δp‖/ρ + |Δψ| ≲ Δθ, plan §4.8). Instead of substepping, the compact
scenarios (`boxInFrontOfWall`, `clutteredField`, `openRoom`, `template`)
now use `Time.Step = 0.025` s, which divides every stop time and reference
breakpoint (0.03 does not). Measured ratio (‖Δp‖/ρ_min + |Δψ|)/Δθ per step:

| Scenario / source | dt | median / 90th pct / max | steps > 1 |
|---|---|---|---|
| box, oracle | 0.05 → 0.025 | 0.31 / 0.86 / 1.59 → 0.14 / 0.41 / 0.68 | 5.4% → 0% |
| box, source (ii) | 0.05 → 0.025 | 0.23 / 1.01 / 2.71 → 0.15 / 0.52 / 1.28 | 10.8% → 0.6% |
| cluttered | 0.05 → 0.025 | max 0.50 → 0.25 | 0% → 0% |

Run times are about 10-16 s (box) and 30 s (cluttered). The rate penalty
acts per step, so it was retuned to keep the same smoothing per second:
R = 6W = diag(6, 6, 1.5) at dt = 0.025 matches 2W at dt = 0.05 (input change
per second: oracle 1.03 vs 1.13, source (ii) 1.38 vs 1.47); 4W was rougher.
Visibility stays 1.000. `movingPair` and `controlTest` keep 0.05 s. Full
suite 110/110. The future EKF will log the per-step ratio rather than
substep.

## 0. 2026-11-14 status note: transport covariance propagation (P6)

Implemented `estimation.transport.propagateCovariance(belief, prediction,
params)` (plan §4.9's permanent F check; methodology §1.2 eqs. 3-6, 11):
`Sigma_bar = F*Sigma*F' + Q`, built from provenance (`FromIndex`,
`FromWeight`) that `estimation.transportBoundary`'s stages now record per
beam. It is called only by the future EKF's `Predict`;
`estimation.transportBoundary` and `estimation.predictBoundaryByTransport`
stay mean-only, confirmed unchanged (`Mean`, `HasReturn`, `Label`,
`ShadowRange`, `FarRange`) on 900 randomized cases across
`openRoom`/`boxInFrontOfWall`/`clutteredField`, with and without
measurement noise or a nonzero input covariance.

- **F (eqs. 3-5):** a blend/overlap beam's two-entry row, an edge beam's
  single-entry row, zero otherwise (disoccluded, new, no-return, or any
  beam clamped to `MaxRange`). The permanent finite-difference check
  (perturbing each old mean by ±1e-6, central difference, on surface beams
  whose label/provenance/`HasReturn` survive the perturbation) measured a
  max error of 3.7e-10 across `openRoom`/`boxInFrontOfWall`,
  rotation-only, translation-only and mixed motions up to ~2 beam
  spacings; eq. 5 as derived (no sign flip) matches.
- **Q (eq. 6):** the motion floor `q0 + qv|dp|^2 + qw*dpsi^2` on every
  beam, plus the eq. 8 edge term `qe,i = (rho_f - rho_n)^2/4` on beams
  within half a beam spacing of a jump pair's transported corner.
- **Hypothesis variances:** disoccluded beams, `(FarRange -
  ShadowRange)^2/12 + q0` (eq. 11); newly-explored beams, `sigma0^2 +
  (kappa*mu_bar*delta)^2` (sec. 4.7), `sigma0 = NewBeamSigmaFraction *
  MaxRange`; both, and no-return beams, have zero cross-covariance with
  the rest of `Sigma_bar` (checked with a nonzero, spatially-correlated
  input covariance).
- **Long run, no correction:** starting from `0.01^2 * I` and the
  noiseless `boxInFrontOfWall` scan as the mean, 20 successive 2 cm / 1°
  steps feeding `Sigma_bar` back as the next prior: `Sigma_bar` stayed
  exactly symmetric after symmetrisation and positive semidefinite
  throughout (min/max eigenvalue ratio ~1e-4, well above the `-1e-12`
  floor); the mean beam variance rose from the initial 1e-4 m^2 to about
  0.01-0.02 m^2 over the first several steps as hypothesis beams mixed in,
  then stayed in the 0.008-0.02 m^2 range.
- **Timing (N = 81):** `propagateCovariance` costs about 2x
  `transportBoundary` per call (measured ~2.5e-4 s vs ~4.9e-4 s); neither
  `transportBoundary` nor `predictBoundaryByTransport` call it, so the CBF
  policy's per-step cost is unaffected.
- `params.ProcessNoiseFloor`, `TranslationNoise`, `RotationNoise`,
  `NewBeamSigmaFraction` and `NewBeamSlope` are starting values (plan
  §4.8), to be tuned by the normalised error per beam once the EKF correct
  step exists (stage 6).

Review fixes (same day): two rounding effects at zero motion made a
stationary observer's prediction wrong although its mean was exact. Beams n
and f of a jump pair sit exactly half a beam from the mid-beam corner, and
rounding put them inside the q_e test, adding (rho_f - rho_n)^2/4 (0.255 m^2
at the box) to the box edges every step. And the sector-edge beams fell
just outside their own pair's bracket, becoming "new" with variance
sigma0^2. The half-beam test is now strict up to a relative 1e-9, and the
bracket test tolerates 1e-12 rad. Means and HasReturn are unchanged on 900
randomized cases (largest difference 9e-16); labels changed only in 78 of
the 90 zero-motion cases (to the correct blend/no-return) and in none of
the 810 moving ones.

Verified: `TestTransport` 31/31; full suite `runtests('tests')` 110/110
(headless). Not verified: desktop graphics (unchanged by this commit, so
still as last recorded below); the NEES-based tuning of the new
parameters, which needs the EKF correct step.

## 0. 2026-11-14 status note: input-rate penalty and side-by-side replay

The CBF-QP cost now includes `(u − u_prev)ᵀR(u − u_prev)`, with
`InputRatePenalty` R = 2W = diag(2, 2, 0.5) by default and the previous
applied input kept in the policy state (fallback steps included). It damps
the closed-loop back-and-forth at the visibility margin, where the nearest
polygon edge switches between steps and the gradient flips. Measured on
`boxInFrontOfWall` (R = 0 → R = 2W):

| Source | TrueVisible | Min h | Slack steps | Mean / 90th pct per-step input change | Gradient flips > 90 deg |
|---|---|---|---|---|---|
| Oracle | 1.000 → 1.000 | −0.033 → −0.032 | 0 → 0 | 0.126 / 0.406 → 0.057 / 0.131 | 10 → 6 |
| Source (ii) | 1.000 → 1.000 | −0.052 → −0.034 | 17 → 5 | 0.176 / 0.716 → 0.074 / 0.177 | 29 → 18 |

R = 4W and 16W smooth further at the cost of responsiveness; 2W was chosen.
`clutteredField` barely exercises the controller and is unaffected. The
checkpoint-2 comparison table below was measured with R = 0.
`viz.animateComparison` replays several runs side by side on the same time
grid (true visible polygon, trajectories, applied gradient direction);
`scripts/compareGradientSources.m` ends with it. Verified: full suite
101/101 (headless). Not verified: desktop viewing of the replay.

## 0. 2026-11-14 status note: edges, disocclusion, and the transport predictor (checkpoint 2)

Implemented, completing checkpoint 2 of `docs/matlab-implementation-plan.md`
§9's build-order deviation: `estimation.transport.edgeAndShadowCandidates`
(eqs. 8-10, the mid-beam corner and shadow-edge crossing; decisions D1-D2,
D4), `estimation.transport.applyFreeSpaceHypothesis` (eq. 11, the free-space
blend behind a disocclusion; decision D3's `FreeSpaceFraction` baseline
η = 0.5), and `estimation.predictBoundaryByTransport`, now gradient source
(ii) rather than a placeholder (decisions D5-D6). `estimation.
transportBoundary`'s labels are now `blend`, `overlap`, `edge`,
`disoccluded`, `no-return`, or `new` (the `jump-gap` placeholder label is
gone); its output adds `IsSupported`, `ShadowRange`, and `FarRange`.
`control.compareGradients` and `scripts/compareGradientSources.m` give an
offline, per-step comparison of source (ii) against the oracle on an
existing run. Not yet implemented: covariance propagation (F, Q) and the
EKF (sources iii-iv).

Verified: `tests/TestTransport.m` (22/22), `tests/TestControl.m` (22/22),
and the full suite, `runtests('tests')` (98/98), on 2026-11-14 (headless).
Zero motion reproduces the belief's mean and `HasReturn` exactly (openRoom,
boxInFrontOfWall, and a synthetic isolated single-ray surface, decision
D4). A hand-built corner (an isolated post flanked by open space, slid
0.2 m sideways) matches hand-computed s_i and r_far,i to the precision of
an independent recomputation of eqs. 8-11. In `boxInFrontOfWall`, sliding
the observer ±0.03-0.06 m sideways or 0.03-0.06 m forward never bridges the
box/wall gap except through a `disoccluded` beam; a 0.06 m slide produces
an `overlap` beam at the box's own range; a 0.005 m slide resolves the
box/wall boundary to `edge` beams at the near pair's own transported range.
`r_far` matches the wall's flat-wall geometry (`1.8 / cos(theta)`) to
1e-3 m. `estimation.predictBoundaryByTransport` matches
`fov.boundaryFromRanges` on the belief's own mean at zero motion, and its
CBF gradient agrees in sign with the oracle's at the three hand-checked
poses of `docs/matlab-implementation-plan.md` §7.2/stage 7 (corner shadow,
behind the box face, no-obstacle range arc), with a measured angle of
17.55 deg at the corner-shadow pose (bounded at 30 deg), |dh/dx| = 0.156
behind the box face, and |dh/dpsi| ≈ 6e-17 on the range arc with no
obstacles. Source (ii) runs `boxInFrontOfWall` closed-loop, headless, and
deterministically (two runs agree exactly).

Newly explored beams are filled from the nearest transported old point,
not the nearest resampled beam: open stays open, a surface with a
same-surface old neighbour is extended, and an isolated return (a surface
seen by one ray) is inherited. Before this, a box seen only by the
outermost ray was dropped whenever a gradient sample moved that point
between new beams, and source (ii) then pointed away from the oracle.

Gradient comparison on `boxInFrontOfWall` (`control.compareGradients`
against the oracle predictor built from each run's own config, plan §8.2;
status counts are the statuses each run applied):

| Run | TrueVisible fraction | Applied status counts (nominal/corrected/slack) | Median / 90th pct angle to oracle (deg) | Steps > 90 deg |
|---|---|---|---|---|
| Oracle-driven | 1.000 | 67 / 173 / 0 | 24.0 / 128.4 | 39 |
| Source (ii)-driven, noiseless | 1.000 | 65 / 158 / 17 | 19.6 / 100.6 | 25 |
| Source (ii)-driven, `RangeNoiseStd = 0.01`, `Seed = 1` | 1.000 | 65 / 160 / 15 | 18.1 / 117.0 | 26 |

Before the fill change the source (ii) run had 40 steps above 90 deg, 39 of
them from the dropped edge surface. The remaining large angles concentrate
where the leader sits at the box corner near the sector edge. There the
gradient samples (1-2 beams) probe within the half-beam corner uncertainty
of the mid-beam estimate (methodology §1.2, the q_e term). Whether such a
beam hits the near surface is undetermined by the scan, and the methodology
resolves it through variance, not the mean. An attempted rule that let the
corner's near side override beams claimed by the adjacent open pair fixed
the traced step but created false edges elsewhere (source (ii) TrueVisible
fell to 0.685) and was reverted. The candidate remedy is the §1.4
extension: weighting the gradient fit by each sample's predicted variance,
once covariance (P6) exists. Not
verified: desktop graphics
(`viz.plotTransportCheck`, `viz.plotGradientComparison`, and
`scripts/checkTransport.m`'s and `scripts/compareGradientSources.m`'s plots
were only run headless/smoke-tested invisibly).

## 0. 2026-11-13 status note: mean-only boundary transport (checkpoint 1)

Implemented, ahead of the staged order in `docs/matlab-implementation-plan.md`
§9 (see that section's build-order-deviation note): `estimation.
defaultTransportParams` (the eq. 7 jump-test constants), `scenarios.openRoom`
(plan scenario S1, an enclosed room with no depth jumps), and `estimation.
transportBoundary(belief, pose, params)`, the mean-only transport and
resampling core (`docs/metodologia.pdf` §1.2, eqs. 1, 2, 7). It transports
every old beam's endpoint to a hypothetical pose and resamples onto the same
fixed grid: same-surface old pairs blend (eq. 2, nearest-candidate collision
rule), a no-return pair predicts the range cap, a mixed or jump-failing pair
and any beam with no bracketing pair extend the nearest covered surface
(labelled `jump-gap` or `new` respectively). It does not yet propagate
covariance, place a corner between a jump pair (eqs. 8-10), apply the
free-space disocclusion fraction η (eq. 11), or wrap into a `BoundaryPredictor`
polygon (`estimation.predictBoundaryByTransport` is still the unimplemented
placeholder; it will call this function). `+viz/plotTransportCheck.m` and
`scripts/checkTransport.m` give a replay-only comparison plot.

Verified: `tests/TestTransport.m` (12/12) and the full suite,
`runtests('tests')` (84/84), on 2026-11-13 (headless). Measured errors:
blend beams match an independent truth cast to 4e-16 m at an exact
beam-multiple rotation, to 3.6e-4 m at a 0.4-beam fraction, and to 3.9e-4 m
under translation and mixed rotation+translation (sub-mm, as expected from
the within-surface linear-interpolation error); newly-explored beams extend
a flat wall to 2e-15 m; one beam at a front/side-wall corner cusp (continuous
range, discontinuous slope, not caught by the eq. 7 range-difference jump
test) reaches 3.5e-3 m, a known limitation until the corner estimate (eqs.
8-10) lands. Not verified: desktop graphics (`viz.plotTransportCheck` was
only smoke-tested invisibly).

## 0. 2026-11-12 status note: boundary predictor seam

`control.makeSignedDistanceCbfPolicy` now takes a required
`config.BoundaryPredictor`, `boundary = predictor(belief, pose)`, in place of
the optional `BoundarySource(observation, pose)`. The frozen-belief default
(current ranges moved rigidly to the queried pose) was removed: it is not one
of the methodology's sources and gave wrong-sign gradients near occluders.
The oracle predictor is the baseline: scenario factories and
`scripts/runMovingPair.m` wrap the new `fov.visibleBoundaryAt` (a single
noiseless `fov.castRays` at the queried pose), replacing
`control.makeOracleBoundarySource`. The methodology's predictor (transport of
the belief mean to the queried pose, then the polygon from the predicted
mean; `docs/metodologia.pdf` uses the expected boundary, not a confidence
bound) has a placeholder,
`estimation.predictBoundaryByTransport`, which errors until implemented.
Invalid-geometry fallbacks now report `invalid-geometry-fallback`, and the
`BoundarySource` diagnostics field was dropped.

The policy was then split into predict → barrier → gradient → solve: the
least-squares gradient moved to `control.barrierGradient` and the slack QP,
its status and its zero-authority/QP-failure fallbacks to
`control.solveCbfQp`. Closed-loop runs of `boxInFrontOfWall`, `controlTest`
and `clutteredField` (with range noise) gave identical inputs and
diagnostics to the pre-split policy. New tests exercise the solver with
hand-picked constraints and the gradient on an exactly linear barrier.

Verified: `tests/TestControl.m` (18/18), `tests/TestRayCasting.m` and
`tests/TestSimulation.m` passed on 2026-11-12. The full suite and desktop
replay were not run.

## 0. 2026-10-27 status note: oracle-boundary simulation/control cleanup

Implemented the audit's recommended fixes (`docs/SIMULATION_CONTROL_AUDIT.md`)
ahead of the EKF: `fov.boundaryFromRanges`/`fov.castRays` no longer bridge
depth jumps with a diagonal chord (a conservative radial step vertex is
inserted instead); `fov.isPointVisible` is a new true line-of-sight oracle
used only for `simulation.runScenario`'s `Metrics.TrueVisible` scoring field;
`control.makeSignedDistanceCbfPolicy` now evaluates h directly in world frame
through a replaceable `BoundarySource` (default: the frozen belief polygon,
same as before but expressed in world frame), differentiates it by
least-squares over beam-spacing-scaled samples instead of sub-beam finite
differences, classifies QP status from the constraint geometry instead of
slack magnitude, and falls back to the clipped nominal input instead of zero
on every fallback path; `control.makeOracleBoundarySource` re-casts against
true obstacles per queried pose for the oracle-boundary baseline used by
`scenarios.controlTest` and the new `scenarios.boxInFrontOfWall` (plan
scenario S2); `viz.animateSimulation` appends `h` and policy status to the
world-panel title when available.

Verified: `runtests('tests')` passed 70/70 on 2026-10-27 (headless). Not
verified: desktop graphics replay of either scenario. Closed-loop numbers are
reported in `docs/SIMULATION_CONTROL_AUDIT.md`'s implementation-status
section. No invalid-geometry fallbacks remain in `scenarios.boxInFrontOfWall`;
in its original 10 m layout the target was lost for about 2.5 s where the CBF
constraint was infeasible within the input bounds (`relaxed-with-slack`).

2026-10-28: `scenarios.boxInFrontOfWall` was rescaled to a compact layout
(0.2 m box, wall at x = 1.8 m, 2 m FoV, same 81 rays, leader at 0.1 m/s for
12 s). Headless run: target truly visible on all samples, min `BarrierValue`
-0.033, no slack needed (169 cbf-corrected, 71 nominal-feasible). Inputs are
still not smooth: 53 of 239 steps change an input component by more than 0.2,
so the remaining roughness is not explained by ray spacing alone.

2026-11-12: `fov.castRays` now solves all rays against all stacked obstacle
edges at once, and `metrics.internal.normalizeBoundary` tests all nonadjacent
edge pairs in one vectorized pass. Behavior-preserving: a randomized check of
3000 casts (including grazing, collinear and empty-obstacle cases) and 5000
polygons (2814 self-intersecting) matched the previous implementations
bit-for-bit. Headless run times fell from 143.1 s to 15.5 s
(`clutteredField`), 37.0 s to 5.1 s (`boxInFrontOfWall`) and 1.6 s to 0.3 s
(`movingPair`). `runtests('tests')` passed 70/70.
Follow-up cleanup (same day): the ray/edge solve moved into
`fov.internal.rayEdgeDistances` (commented derivation, collinear case
vectorized), edge stacking into `fov.internal.obstacleEdges`, and
`fov.isPointVisible` now uses both; the per-ray
`fov.internal.raySegmentIntersection` and `fov.internal.polygonEdges` were
removed. A randomized check of 3000 casts and 15000 visibility queries
matched the previous code bit-for-bit. A second pass then simplified it
further: `rayEdgeDistances` treats ray-parallel edges as misses (for convex
obstacles the neighbouring edge reaches the same corner, so only an observer
lying on an obstacle edge changes), `fov.castRays` and `fov.isPointVisible`
dropped validation already done by their callers (`fov.polygonObstacle`,
`simulation.validateScenario`, `control.makeOracleBoundarySource`), and the
unused `Directions` and `NominalBoundary` cast fields were removed. Only the
focused `TestRayCasting` and `TestMetrics` files were rerun; the full suite
was not.

## 1. Active direction and current status

The active workflow is the headless moving-pair simulation, followed by replay.
Static Cartesian field sampling, contour rendering, static scenario plotting,
and the interactive heading explorer are retired; Section 8 preserves their
historical record only. Milestone A is implementation-complete but awaiting its
focused and desktop verification; Milestone B is also implementation-complete
but awaiting focused and desktop verification. Its approved design is a
belief-derived continuous-time CBF-QP baseline evaluated at controller samples,
using the current noisy pass-through belief before the EKF. The known current
leader reference velocity, initial baseline configuration, and invalid-case
behavior are selected for implementation and verification; they must not be
inferred from wall-clock time or hidden oracle data. The runner sample interval
remains documented for zero-order-hold interpretation, but is not an explicit
term in the continuous CBF inequality.

### Current checkpoint-one state

The current checkout contains the following foundation:

- `simulation.runScenario` is a headless, causal, zero-order-held forward-
  Euler runner for a moving observer and leader.
- `sensing.raycastScan` adapts first-return ray casts into a measurement
  structure. It supports return-only Gaussian range noise clamped to
  `[0, MaxRange]`; no-return caps remain unchanged. `fov.castRays` remains the
  noiseless geometry/oracle layer.
- `estimation.makePassThroughEstimator` implements `Initialize`, `Predict`,
  and `Correct`. Its mean copies scan ranges and its sparse covariance is
  exactly zero; it is not an EKF or a confidence claim.
- `control.referencePolicy` is the replaceable policy seam and currently
  returns the configured observer reference.
- Logs contain synchronized `K+1` poses, scans, beliefs, and raw casts for `K`
  intervals. Replay consumes those logs and does not feed history back into an
  estimator. Replay maintains distinct persistent oracle, measurement, and
  belief boundary and range artists.
- `viz.animateSimulation` updates persistent graphics handles and always
  includes the final sample. The shipped replay pacing optimization avoids
  populating disabled ray/impact artists and subtracts render time from the
  requested inter-frame delay. The user has manually observed substantially
  faster replay; automated MATLAB verification of this optimization is still
  unreported.

The Milestone-A implementation is present, but checkpoint acceptance remains
open. The focused `tests/TestSimulation.m` suite was rerun on 2026-09-15 after
the latest frame-export assertion fix and passed all 22 tests. It covers sensor
validation, deterministic same-seed scans, preservation of the global RNG,
preservation of oracle and no-return data, explicit clipping, replay without
resampling, oracle/measurement/belief source separation, labels and styles,
and fixed artist count. The focused controller suite, full MATLAB suite, and
formal desktop graphics checks remain unrun. The user's comment “That looks
great” is recorded as positive manual visual observation/approval of the
Milestone-A result only; it is not a formal desktop graphics or final-frame
verification.

### Foundation acceptance checklist

- [ ] Run the focused checkpoint tests after the latest fixes/additions and
  record the actual result.
- [ ] Run the full MATLAB suite and record the actual result.
- [ ] Manually replay `scenarios.movingPair()` on a desktop and record the
  graphics result, including final-frame inclusion and replay responsiveness.
- [ ] Keep the checkpoint limits explicit: no EKF, pursuit optimization,
  collision response, base-link guarantee, map, occupancy representation, scan
  archive, or hidden-surface model.

## 2. Project contracts that remain in force

### Units, state, and causal order

- Use SI units where applicable and radians for angles.
- World poses are finite `[x, y, yaw]` rows with unwrapped yaw. Applied inputs
  are body-frame `[vxBody, vyBody, omega]` rows.
- Use zero-order-held forward Euler. Both agents advance from the same
  pre-step snapshot.
- For `K` intervals, logs contain `K+1` synchronized poses, scans, and beliefs
  plus `K` interval inputs. The policy sees the current posterior before the
  step. `Predict` receives completed observer motion and the preceding applied
  input; the next scan then goes to `Correct`.
- The runner is deterministic and headless: no figures, timers, pauses, wall-
  clock physics, or unseeded randomness.

### Measurement, belief, and geometry

- The current boundary state is a range vector on a relative angular grid. A
  belief contains `Mean`, `Covariance`, `IsSupported`, `HasReturn`,
  `ObserverPose`, `MaxRange`, `OpeningAngle`, and method/time metadata.
- `HasReturn=false` is censored range-cap/no-return information. It is not an
  obstacle at maximum range and is not initially a Gaussian equality.
- `IsSupported` means only that boundary information is justified in that
  direction. It does not certify a physical return or visibility between rays.
  Unsupported directions must not be silently closed into a visible polygon.
- Checkpoint one keeps the scan and posterior angular grids equal. A later
  sparse sensor may deliberately use `M` physical rays and `N` output bins, but
  only through a separately validated and documented contract change.
- Raw casts are oracle data for simulation, evaluation, and rendering only.
  Estimators receive scans and known motion through the lifecycle, never
  obstacle polygons, raw casts, future inputs, or full logs.
- Belief-derived geometry uses `fov.boundaryFromRanges`; rendering and policy
  code must not bypass the estimator by copying a raw cast boundary.
- Signed distance keeps the convention negative inside, positive outside, and
  zero on the sampled polygon. Invalid, unsupported, degenerate, or
  self-intersecting constructed boundaries produce invalid diagnostics/`NaN`
  distance rather than fabricated visibility. Unexpected errors propagate.

### Ownership map

Keep responsibilities in the existing packages:

| Package | Ownership |
| --- | --- |
| `+fov` | FOV models, obstacle validation, ray geometry, and boundary conversion |
| `+fov/internal` | Low-level geometry helpers |
| `+sensing` | Measurement-only adapters, currently `raycastScan` |
| `+estimation` | `Initialize`/`Predict`/`Correct` estimators and current boundary belief |
| `+simulation` | Scenario validation, schedules, kinematics, causal runner, and logs |
| `+control` | Observer-policy callbacks and the policy seam |
| `+metrics` | Sampled-polygon signed-distance computation |
| `+viz` | Summary, replay, diagnostics, and static frame export |
| `+scenarios` | Reusable dynamic scenario factories |
| `scripts` | Thin experiment/demo entry points |
| `tests` | MATLAB unit and graphics-smoke tests |

Prefer plain structs, small functions, and callbacks. MATLAB Optimization
Toolbox is an intentional required dependency beginning with Milestone B:
`quadprog` is available, and using it avoids adding a custom QP solver and its
non-research implementation/testing burden. Use direct `quadprog`, not
problem-based optimization abstractions, and do not provide or require a
custom fallback QP backend. This is the explicit exception to the general
rule against introducing required dependencies.

## 3. Roadmap alignment and intentional sequence

The revised semester roadmap in
[`probabilistic_fov_project_roadmap.pdf`](probabilistic_fov_project_roadmap.pdf)
defines three research stages:

1. dense ground truth with noisy sparse sensing, filtering/segmentation, and
   no-return handling;
2. deterministic within-segment motion transport followed by EKF covariance,
   support, reset, and forgetting behavior; and
3. reduced rays, history-assisted reconstruction, and a demonstration with the
   existing controller.

The implementation sequence below inserts a narrowly scoped, belief-derived
sampled-polygon continuous-time CBF-QP baseline between sensing visualization
and the EKF. This
is a deliberate, slight deviation from the controller-last ordering: it
validates the complete belief-to-policy seam early and intentionally exposes
how the noisy pass-through estimator causes controller problems before the EKF.
It does not authorize controller redesign, pursuit optimization, collision or
actuator dynamics, base-link guarantees, or claims about true-FoV safety. After
the EKF, the identical policy must be compared using pass-through versus EKF
beliefs; only then should sparse/history-assisted reconstruction and the final
existing-controller demonstration proceed.

## 4. Active implementation sequence

All roadmap acceptance work below remains unchecked until implementation and
the relevant verification are both complete. The substeps are ordered
requirements, not optional suggestions.

### Milestone A — deterministic range noise and clear replay visualization

**Purpose.** Add the first experimental variation without adding a new
persistent/evaluation-metrics program. The implemented result makes the
difference among truth, sensed data, and estimated boundary unambiguous in an
animation.

#### Implemented sensor contract

The sensor configuration now has a zero-noise default and an explicit seed:

```matlab
scenario.Sensor.RangeNoiseStd = 0;
scenario.Sensor.Seed = 0;       % explicit run-local seed
```

The implemented field names and validation follow the existing MATLAB
conventions. The behavior is:

- `RangeNoiseStd=0` reproduces the current noiseless measurement behavior.
- A positive standard deviation adds zero-mean Gaussian measurement noise only
  to actual first returns (`HasReturn=true`). A no-return sample remains
  censored range-cap data with `HasReturn=false`; it must not receive a
  Gaussian equality or become an artificial surface at the cap.
- The raw result from `fov.castRays` remains noiseless oracle data. It is kept
  separate from the noisy `scan` and from the belief.
- The simulation owns the run-local random stream. A seed makes repeated runs
  reproducible, and sampling must not mutate MATLAB's global RNG state. Noise
  is sampled exactly once while the simulation creates each scan. Replay and
  `handles.UpdateFrame` only display logged values and never resample.
- The equal scan/output angular-grid contract remains unchanged. No sparse-grid
  interpolation, smoothing, or cross-ray coupling is introduced by this
  milestone.
- Additive Gaussian samples on returns are clipped to `[0, MaxRange]`, keeping
  scan values finite and physically usable. This policy does not alter
  no-return semantics.

Noise belongs in `+sensing/raycastScan` (or its measurement-only helper), not in
`+fov/castRays`. `simulation.runScenario` passes a seeded run-local
`RandStream`, causing one sample per scan without exposing oracle geometry to
the estimator.

#### Visualization contract

Use persistent handles and the existing replay frame-selection/final-frame
behavior. Clearly distinguish all three data products in both views:

- **World view:** noiseless oracle boundary/rays from the raw cast; noisy scan
  endpoints/boundary reconstructed from `scan.Angles` and `scan.Ranges`; and
  belief-estimated boundary reconstructed from `belief.Mean`. Use distinct
  colors, line styles, and legend labels. Do not hide coincidence when noise is
  zero.
- **Boundary view:** show separate curves for the noiseless oracle, noisy scan
  measurement, and belief mean, with distinct labels/styles; retain the
  covariance annotation/band when a future estimator provides one.
- Unsupported belief portions remain hidden or segmented rather than joined
  into a closed polygon. A noisy scan itself may be rendered only according to
  its valid measurement contract.

Keep `ShowRays`/`ShowHitPoints` semantics, fixed graphics handles, and the
shipped optimization. Do not add video export, persistent scan archives, or
new evaluation metrics. Existing checkpoint diagnostics may remain; this
milestone adds only transient display state needed to explain the three curves.

#### Milestone-A checklist and acceptance

- [ ] Validate zero-noise default, positive-noise validation, explicit seed,
  and run-local reproducibility without global-RNG mutation.
- [ ] Verify noise is applied only to first returns and no-return flags/range
  caps remain censored data.
- [ ] Verify raw casts are unchanged/noiseless and replay does not resample.
- [ ] Verify noisy scan and belief geometry are both sourced from their own
  fields, not raw-cast geometry.
- [ ] Verify world and boundary legends/styles distinguish oracle, noisy scan,
  and belief estimate while artist counts remain fixed across frames.
- [ ] Verify zero-noise replay is backward-compatible with the current
  checkpoint display.

**User-run verification after implementation:**

```matlab
run('startup.m');
scenario = scenarios.movingPair();
scenario.Sensor.RangeNoiseStd = 0;
scenario.Sensor.Seed = 17;
first = simulation.runScenario(scenario);
second = simulation.runScenario(scenario);
assert(isequal(first.Scans, second.Scans));
scenario.Sensor.RangeNoiseStd = 0.05;
noisy = simulation.runScenario(scenario);
viz.animateSimulation(noisy, 'ShowRays', true, 'ShowHitPoints', false);
```

Also run the focused test command in Section 5, inspect a desktop replay with
noise enabled and disabled, and record actual outcomes. Do not treat this
manual visualization check as an automated or full graphics pass.

**Implementation status (2026-09-10):** `RangeNoiseStd` and `Seed` are now
validated sensor fields with zero-noise defaults in `scenarios.movingPair`.
`simulation.runScenario` owns a seeded local `RandStream`; `sensing.raycastScan`
adds clipped Gaussian noise only to first returns and leaves capped no-returns
unchanged. Replay distinguishes oracle, measurement, and belief boundaries and
ranges with persistent artists. The focused tests listed above were added but
not run, so all Milestone-A checklist items remain unchecked pending the
focused commands and desktop replay. The positive user observation “That looks
great” does not establish a formal graphics, final-frame, focused-test, or
full-suite result.

### Milestone B — belief-derived sampled-polygon continuous-time CBF-QP baseline

Implement a deliberately small continuous-time CBF-QP policy through the
existing `+control` seam, before the EKF. This is explicitly authorized for
Milestone B. Its experimental purpose is to observe how the noisy pass-through
estimator causes controller problems before filtering; it is not a claim that
the pass-through belief is reliable.

The policy uses only the current observation, current belief, configured
reference, and the causally available current leader reference velocity. It
must never consume raw casts, obstacle polygons, future inputs, or full logs.
The known leader-pose assumption remains explicit: `p` is the current known
target/leader position supplied by the checkpoint observation, not an
estimated target state. The policy's geometry is constructed only from the
current belief, never directly from a scan, raw cast, obstacle polygon, future
input, or full log. Unsupported directions remain unsupported; the policy must
not fabricate a closed visible polygon or silently substitute oracle
visibility.

#### Barrier and continuous sampled-controller contract

Let `F` be the sampled polygon constructed only from the current belief fields.
It is represented and frozen in the observer-local frame for the entire
control calculation. Reconstruct it neither from obstacles, a map, nor raw
casts, and never resample sensing noise. Refresh `F` only from the next
posterior. Let `d(p,F)` be the existing signed Euclidean distance, with
negative values inside the polygon, positive values outside, and zero on its
boundary. Use a named configuration field `DistanceMargin` rather than `eps`
(`eps` is a MATLAB builtin and this margin has metre units). The barrier is

```text
h = -(d(p,F) + DistanceMargin)
  = -d(p,F) - DistanceMargin.
```

Thus `h >= 0` means that the known target/leader point is at least
`DistanceMargin` inside the sampled estimated polygon. This is an interior
condition for the estimated polygon, not a clearance guarantee for continuous
visibility or the oracle FoV.

Numerically calculate the barrier gradients with respect to observer world pose
`x_o = [x,y,yaw]` and target world position `p`, using the frozen local belief
polygon and the coordinate transforms. For an observer-pose perturbation,
transform the fixed local polygon/point relationship through the perturbed
observer pose; do not rebuild the polygon from any external geometry. Use
central differences where possible, with the actual unequal displacements near
a domain boundary and a one-sided difference when only one side is usable.
Separate position and yaw perturbation units. The initial configuration is
`PoseFiniteDifferenceStep = [1e-3, 1e-3, 1e-5]`, where the first two entries
are metres and the third is radians. Nonfinite or otherwise unusable gradient
results use the documented fallback.

Observer control is body-frame `u = [vxBody; vyBody; omega]`. Map it to the
observer world-pose rate with

```text
G_o(yaw) = [[cos(yaw), -sin(yaw), 0],
            [sin(yaw),  cos(yaw), 0],
            [0,         0,        1]].
```

The target-motion model is resolved: use the known current leader reference
velocity. Convert its body-frame translational components to world velocity
using the current leader yaw,
`v_p = R(yawLeader) * [vxLeaderBody; vyLeaderBody]`. The leader yaw
rate does not directly move the target point instantaneously. The runner must
make this current-interval reference available causally to the policy; it is
not a future input. Both agents still advance from the same pre-step snapshot.

At each controller sample, enforce the continuous sampled-controller CBF
inequality

```text
grad_xo(h) * G_o * u + grad_p(h) * v_p + CbfRate*h + delta >= 0,
```

where `CbfRate = alpha > 0` has units `1/s` and `delta >= 0` is slack in
barrier-rate units. Define

```text
a = grad_xo(h) * G_o;
targetDrift = grad_p(h) * v_p;
b = -CbfRate*h - targetDrift;
```

so the affine constraint is `a*u + delta >= b`. The inequality is evaluated
at sample instants under the runner's zero-order hold. It does not by itself
guarantee intersample behavior or safety for the true/oracle FoV.

The Python formulation's additional gamma scaling of both `h` and its gradient
is intentionally omitted: absent slack, that common scaling largely cancels
from the inequality. Python `alpha` corresponds to `CbfRate` here, keeping the
policy in continuous barrier-rate units.

#### QP variables, objective, and direct `quadprog` contract

Use `z = [u; delta]` and minimize

```text
0.5*(u-u_ref)'*W*(u-u_ref) + 0.5*rho*delta^2
```

subject to the finite input bounds, `delta >= 0`, and the continuous affine
CBF inequality. Assemble the direct `quadprog` inputs as

```matlab
H = blkdiag(W, rho);
f = [-W*u_ref; 0];
A = [-a, -1];
bIneq = -b;                 % equivalently CbfRate*h + targetDrift
lb = [uMin; 0];
ub = [uMax; Inf];
```

`W` must be symmetric positive definite, `rho` must be positive, and all
dimensions and values must be finite apart from the intentional `Inf` upper
bound for slack. Translational and angular weights must account for their
different units/scales. Validate a finite three-component nominal reference,
finite ordered bounds, an admissible bounded zero command for the fallback,
finite nonnegative `DistanceMargin`, positive finite `CbfRate`, and positive
finite `PoseFiniteDifferenceStep` entries. The initial baseline defaults are:

```matlab
Policy.DistanceMargin           = 0.1;             % metres
Policy.CbfRate                  = 4;               % 1/s
Policy.InputLower               = [-0.5; -0.5; -1];
Policy.InputUpper               = [ 0.5;  0.5;  1];
Policy.InputWeights             = diag([1, 1, 0.25]);
Policy.SlackPenalty             = 1e4;
Policy.PoseFiniteDifferenceStep = [1e-3; 1e-3; 1e-5]; % m, m, rad
```

These are initial baseline defaults, not universal guarantees. The known
current leader reference velocity is the resolved target input model and is
provided causally by the runner. The value `CbfRate=4` is first-order
equivalent to the prior `gamma` of about `0.2` at a `0.05 s` sample interval,
but the continuous inequality does not require that interval as a parameter.
The sample interval must remain documented for zero-order-hold experiments
and intersample limitations. An equivalent `W` name may be used if the
surrounding configuration convention requires it, but its stored/documented
meaning must remain explicit.

Call `quadprog` directly with

```matlab
options = optimoptions('quadprog', 'Algorithm', 'active-set', ...
                       'Display', 'off');
[z, ~, exitFlag, output] = quadprog(H, f, A, bIneq, [], [], ...
                                    lb, ub, x0, options);
```

Use the bounded nominal input
`uInitial = min(max(u_ref, uMin), uMax)` and
`initialSlack = max(0, b - a*uInitial)`, then `x0 = [uInitial;
initialSlack]`. This makes the starting point feasible for the affine CBF
constraint. Positive slack means the estimated barrier-rate condition was
relaxed. MATLAB Optimization Toolbox is a required dependency beginning with
this milestone because `quadprog` is available and a custom solver would add
implementation and testing burden unrelated to the research contribution.
Do not add a custom or problem-based fallback backend. If `quadprog` is
unavailable, report a clear missing-Optimization-Toolbox dependency error;
this is distinct from a solver failure after the dependency is available.

If `exitFlag <= 0` or the returned solution/diagnostics are nonfinite, use the
documented bounded zero-command fallback and record the failure. The fallback
is an operational experiment fail-safe, not a collision, visibility, or safety
guarantee. A fixed-zero or otherwise authority-free bound configuration is
reported as `zero-control-authority`, not as successful CBF correction.

#### Numerical-gradient and post-solve diagnostics

The transient policy diagnostics are:

- `SignedDistance`, `BarrierValue`, `ObserverPoseGradient`,
  `TargetPositionGradient`, and `BodyInputCoefficient`/`a`;
- `TargetDrift`, `NominalInput`, `AppliedInput`, and `Slack`;
- the continuous affine `ConstraintResidual = a*u + delta - b`;
- `ActiveBounds`, `QpExitFlag`, and `QpIterations`;
- finite-difference mode/quality information where useful; and
- a status such as `nominal-feasible`, `cbf-corrected`,
  `relaxed-with-slack`, `zero-control-authority`,
  `invalid-belief-fallback`, `unusable-gradient-fallback`, or
  `qp-failure-fallback`.

No nonlinear post-solve barrier diagnostic is computed in this formulation.
First run the identical policy
with the noisy pass-through belief so chattering, nearest-edge switching,
slack activation/QP relaxation, fallback behavior, and true-FoV violations can
be visualized. Later run the identical policy against the EKF belief. This is
a continuous sampled-controller CBF for the estimated sampled polygon only;
it is not a guarantee for the oracle/true occluded FoV, intersample
visibility, collision avoidance, or base-link safety.

#### Implemented architecture and checklist

Keep the existing policy replaceable and use plain structs, small functions,
and callbacks. `+control/makeSignedDistanceCbfPolicy.m` implements the policy
and direct `quadprog` assembly without a framework, registry, middleware, or
custom QP backend. Geometry remains in `+fov`, the policy and QP seam in
`+control`, and computation separate from plotting.

**Implementation status (2026-09-10):**
`control.makeSignedDistanceCbfPolicy` now constructs frozen belief-local
geometry, calculates continuous observer-pose and target-position finite-
difference gradients, incorporates the causal known leader reference velocity,
and solves the bounded slack QP with direct `quadprog`. `simulation.runScenario`
now exposes `LeaderReference` in the current policy observation. Focused
`TestControl` and simulation-seam tests were added but not run. Milestone B
remains unchecked pending focused/full MATLAB verification and zero/noise desktop
inspection; no true-FoV or safety result is claimed.

**Acceptance criteria.** Milestone B is accepted only after the complete
belief-only continuous barrier/QP contract, validation, numerical-gradient
handling, diagnostics, and bounded fallbacks are implemented; focused tests
cover the cases below; deterministic zero/noise pass-through runs have been
inspected; and the results are recorded without claiming true-FoV safety.
Until then every item below remains unchecked.

- [ ] Implement the belief-derived sampled-polygon barrier, frozen observer-
  local geometry, continuous sampled-controller inequality, and causal known
  leader-reference-velocity input.
- [ ] Implement direct `quadprog` use with the stated options, matrices,
  bounded nominal feasible start, finite bounds, slack, and bounded zero-command
  fallback; do not add a custom QP backend.
- [ ] Validate Optimization Toolbox/`quadprog` availability and clear missing-
  dependency error messaging.
- [ ] Validate `DistanceMargin`, `CbfRate`, input bounds, `InputWeights`,
  `SlackPenalty`, and `PoseFiniteDifferenceStep` dimensions, units,
  finiteness, and positivity/definiteness requirements.
- [ ] Test body-to-world observer mapping and known leader translational
  drift, including the fact that leader yaw rate has no instantaneous target
  position contribution.
- [ ] Test central and one-sided/unequal observer-pose finite differences,
  finite-difference quality reporting, and rejection of unusable gradients.
- [ ] Test continuous CBF/QP assembly and signs, nominal-feasible unchanged
  control, corrective control, input bounds, slack activation, solver exit
  handling, and fallback behavior where testable.
- [ ] Test invalid and unsupported belief geometry, including degenerate and
  self-intersecting boundaries, with `invalid-belief-fallback` diagnostics.
- [ ] Prove with injected-belief tests that geometry comes from belief output,
  never raw casts, obstacle polygons, future inputs, or full logs; verify that
  sensing is not resampled during control or replay.
- [ ] Verify deterministic behavior with explicit sample configuration and
  repeated noisy/pass-through runs.
- [ ] Run the policy with zero-noise and noisy pass-through beliefs and record
  chattering, switching, slack, fallback, and true-FoV observations without
  treating them as safety results.
- [ ] Keep the controller limited to the approved baseline; do not add
  controller redesign/proofs, pursuit optimization, collision/actuator
  dynamics, base-link guarantees, or true-FoV safety claims.

**User-run verification after implementation:**

```matlab
run('startup.m');
scenario = scenarios.movingPair();
scenario.Observer.Policy = control.makeSignedDistanceCbfPolicy();
scenario.Sensor.RangeNoiseStd = 0;
scenario.Sensor.Seed = 17;
zeroNoise = simulation.runScenario(scenario);
scenario.Sensor.RangeNoiseStd = 0.05;
noisy = simulation.runScenario(scenario);
viz.plotSimulationSummary(noisy);
viz.animateSimulation(noisy, 'ShowRays', false, 'ShowHitPoints', true);
results = runtests('tests/TestControl.m');
table(results)
results = runtests('tests/TestSimulation.m');
table(results)
```

The constructor above uses the documented initial defaults; an optional scalar
configuration struct overrides those fields. Focused controller tests now exist
in `tests/TestControl.m` but have not been run. Separately inspect nominal-
feasible, corrected, slack, invalid-belief, unusable-gradient, and solver-
fallback runs; record actual MATLAB and desktop outcomes rather than inferring
them from code or plotted appearance.

### Milestone C — motion-aware first-boundary EKF

The EKF is the third major milestone and must be implemented in the following
ordered substeps. Do not collapse them into one untestable estimator rewrite.

1. **Surface segmentation and depth jumps.** Identify supported first-surface
   segments and discontinuities before interpolation. Never interpolate,
   smooth, or couple covariance across an obstacle-silhouette/depth jump.
2. **Explicit support and no-return semantics.** Keep support separate from
   `HasReturn`. A censored no-return is not initially a Gaussian equality;
   newly exposed or unjustified directions stay unsupported.
3. **Fixed-view Gaussian measurement correction.** With the observer view held
   fixed, correct valid first-return bins using a documented measurement noise
   model and dimensions. Restrict associations/covariance coupling to a single
   supported segment.
4. **Deterministic within-segment rotation/translation transport.** Transport
   supported boundary points into the new observer frame using known completed
   motion. Resample only within the same segment, with deterministic behavior
   at valid associations.
5. **Jacobians and covariance propagation.** Add local transition Jacobians,
   process noise, and covariance propagation only where the segment and
   interpolation associations remain unchanged. Validate symmetry, dimensions,
   finiteness, and nonnegative variances.
6. **Exposure, FoV exit, reset, and forgetting.** Newly exposed directions get
   an explicit unsupported/reset policy; surfaces leaving the current FoV are
   forgotten. Remove stale cross-correlations instead of retaining hidden
   surfaces for later reuse.

The EKF state remains only the current observer-frame boundary belief and its
support/uncertainty. Do not add a world map, occupancy grid, persistent map
memory, scan archive, hidden-surface model, or global smoothing. Keep equal
scan/output grids through this milestone; a later sparse-grid contract requires
its own validation, tests, and documentation.

#### Milestone-C checklist and acceptance

- [ ] Implement and test segmentation/depth-jump boundaries before any
  cross-ray interpolation or covariance coupling.
- [ ] Implement and test support, return, and censored no-return behavior.
- [ ] Implement fixed-view correction and verify measurement-noise dimensions
  and covariance validity.
- [ ] Implement deterministic within-segment rotation and translation
  transport, including pure rotation, translation toward/along a wall, and
  corner exposure cases.
- [ ] Add local Jacobians and covariance propagation with tests for symmetry,
  finite values, and correct dimensions.
- [ ] Implement newly exposed-surface reset, FoV exit, and forgetting tests.
- [ ] Verify the estimator receives only scans and motion through
  `Initialize`/`Predict`/`Correct`, never oracle geometry or log history.
- [ ] Verify unsupported portions are not rendered or evaluated as a closed
  visible polygon.

**User-run verification after implementation:**

```matlab
run('startup.m');
results = runtests('tests/TestSimulation.m');
table(results)
scenario = scenarios.movingPair();
scenario.Sensor.RangeNoiseStd = 0.05;
scenario.Sensor.Seed = 17;
result = simulation.runScenario(scenario);
viz.animateSimulation(result, 'ShowRays', false, 'ShowHitPoints', true);
```

Add focused EKF tests to the appropriate test class before using this command;
record the actual focused result and the desktop replay result.

### Milestone D — belief comparison, sparse rays, and final demonstration

After Milestone C, compare the sampled-polygon continuous-time CBF-QP
baseline's behavior when driven by pass-through belief versus EKF belief. Keep
comparison diagnostics scoped to the experiment and visualization; do not turn
them into a new metrics program.
Only after that comparison:

- deliberately reduce physical ray count and introduce history-assisted
  reconstruction with a documented `M`-ray/`N`-output contract;
- report unsupported directions explicitly rather than improving apparent
  error by withholding predictions; and
- supply the resulting first boundary to the existing controller for the final
  demonstration. This is an interface demonstration, not controller
  redesign, proof, pursuit optimization, or a safety guarantee.

#### Milestone-D checklist and acceptance

- [ ] Compare pass-through and EKF belief under the same scenario and control
  law before reducing rays.
- [ ] Add sparse-grid validation, segmentation-aware history reconstruction,
  and explicit unsupported-direction reporting.
- [ ] Demonstrate the existing controller using the final estimated boundary.
- [ ] Record finite-return error, supported fraction, exposure recovery, and
  runtime only if the project later explicitly authorizes that evaluation
  study; these are not current work.

## 5. Verification plan and commands

No verification command has been run as part of this documentation update.
After each implementation milestone, run the smallest relevant focused suite,
inspect the output, and update this document with the actual date and result.
If MATLAB or desktop graphics are unavailable, say so and leave the checklist
unchecked.

### Focused simulation verification

```matlab
run('startup.m');
results = runtests('tests/TestSimulation.m');
table(results)
```

This suite should cover synchronization, body/world angle conversion,
no-return/support semantics, deterministic seeded sensing, estimator-bypass
prevention, policy fallback, and fixed-handle replay as those features are
implemented. Milestone-B focused coverage should also cover body-to-world
observer mapping, known leader translational drift,
central and one-sided observer-pose gradients, continuous CBF/QP assembly and
signs, `quadprog` availability and clear dependency errors, nominal-feasible
unchanged control, corrective control, bounds, slack, solver exit handling and
bounded fallback, invalid/unsupported geometry, belief-not-oracle sourcing,
deterministic noisy/pass-through runs, and no sensing resampling. Add those
tests to the appropriate controller test class; none of these new Milestone-B
checks are currently verified.

### Milestone-B controller verification

Before marking Milestone B accepted, run commands such as:

```matlab
run('startup.m');
assert(~isempty(which('quadprog')), ...
       'Milestone B requires MATLAB Optimization Toolbox and quadprog.');
results = runtests('tests/TestControl.m');
table(results)
results = runtests('tests/TestSimulation.m');
table(results)
```

The controller tests should exercise the full planned checklist, including
missing-`quadprog` error messaging in an isolated test where available, rather
than installing a custom QP backend. Repeat the deterministic zero-noise and
noisy pass-through scenario runs from Milestone B and inspect diagnostics and
replay separately. Record actual results and leave every new checklist item
unchecked until implementation and verification both exist.

### Full verification

```matlab
run('startup.m');
results = runtests('tests');
table(results)
```

For graphics-affecting changes, also run on a desktop:

```matlab
run('startup.m');
scenario = scenarios.movingPair();
result = simulation.runScenario(scenario);
viz.plotSimulationSummary(result);
viz.animateSimulation(result);
```

Changing replay speed or frame rate must not change logged arrays. The final
frame must be shown. These manual checks are not substitutes for the MATLAB
suite, and no graphics pass should be claimed without actually performing it.

## 6. Risks, guardrails, and open decisions

- **Noise and reproducibility:** `RangeNoiseStd`/`Seed` names, seed validation,
  run-local random-stream construction, and clipping returns to `[0, MaxRange]`
  are resolved and implemented. Milestone-A verification remains pending; the
  future statistical interpretation of noise and filter semantics remains open.
  Never use an unseeded/global RNG or add noise in `fov`.
- **Censoring:** no-return observations must remain separate from returns in
  sensing, correction, plotting, diagnostics, and tests.
- **Depth discontinuities:** no global interpolation, smoothing, or covariance
  coupling across segments. A jump is a structural boundary, not noise to be
  blurred away.
- **Support and forgetting:** high covariance alone does not create
  information. Newly exposed directions need a justified observation or
  within-segment rule; surfaces outside the current FoV are forgotten.
- **CBF-QP limitations:** Milestone B is explicitly authorized to use the
  continuous sampled-controller barrier and direct `quadprog` contract above.
  The polygon is frozen in the current observer-local belief frame during each
  calculation, the target drift is based on the known current leader
  reference velocity, and gradients are numerical. Sample-instant enforcement
  under zero-order hold does not guarantee intersample behavior or safety for
  the true/oracle FoV; do not present it as a safety proof.
- **QP dependency and failure:** MATLAB Optimization Toolbox/`quadprog` is a
  deliberate required dependency beginning with Milestone B. Missing toolbox
  support must produce clear error messaging, not a custom solver or silent
  backend substitution. Solver failure, nonfinite output, invalid belief, or
  unusable gradients use the bounded zero-command fallback and diagnostics.
- **Controller reference and authority:** the policy minimally modifies the
  bounded nominal reference. The initial baseline defaults are
  `InputLower=[-0.5;-0.5;-1]`, `InputUpper=[0.5;0.5;1]`,
  `DistanceMargin=0.1 m`, `CbfRate=4 1/s`,
  `InputWeights=diag([1,1,0.25])`, `SlackPenalty=1e4`, and
  `PoseFiniteDifferenceStep=[1e-3;1e-3;1e-5]` in m, m, rad. They are
  configuration baselines, not universal guarantees. Positive slack is a
  relaxed estimated-set condition, not a guarantee; lack of authority is
  reported explicitly.
- **Resolved target model and remaining tuning:** use the known current
  leader reference velocity, converted from body-frame translation with the
  current leader yaw; leader yaw rate has no instantaneous target-point
  contribution. The target model and initial defaults are resolved. Remaining
  implementation tuning and verification are open. No explicit controller time
  step is required in the continuous inequality, but the simulation sample
  interval must remain documented and intersample limitations must remain
  explicit. Never infer causal inputs from wall-clock timing, raw casts, or
  replay history.
- **Geometry approximation:** sampled-polygon signed distance is exact only for
  the constructed sampled polygon, not ideal continuous visibility. Invalid
  geometry must remain invalid rather than repaired silently.
- **Estimator boundaries:** the estimator must not receive polygons, raw
  casts, future inputs, or full replay logs. Offline logs are not memory.
- **Scope:** do not add SLAM, occupancy, persistent maps, hidden surfaces,
  scan archives, pursuit optimization, actuator/collision dynamics, base-link
  guarantees, ROS/CrazySim, interactive physics, video export, or claims about
  true-FoV safety. A narrowly scoped Milestone-B continuous-time CBF-QP baseline
  and its Optimization Toolbox dependency are the explicit approved
  exceptions; do not expand them into controller redesign/proofs, pursuit
  optimization, a custom QP backend, or a general safety program.

## 7. Checkpoint-one handoff and current acceptance record

The supported handoff remains:

```matlab
run('startup.m');
scenario = scenarios.movingPair();
result = simulation.runScenario(scenario);
viz.plotSimulationSummary(result);
viz.animateSimulation(result);
```

Configuration can change time bounds, step, independent velocity schedules,
obstacles, FoV parameters, ray count, and initial poses without editing the
runner. The leader pose is intentionally known to the policy in this
checkpoint. There is no pursuit, collision response, continuous visibility
guarantee, or base-link guarantee.

**Acceptance record:** `tests/TestSimulation.m` passed 22/22 on 2026-09-15
after the latest frame-export assertion fix. The focused controller suite, full
MATLAB suite, and required desktop graphics replay remain open. The reported
faster replay is a manual performance observation only.

## 8. Retired static field, contour, and UI phases

These phases document work that was completed and then retired during the
pre-EKF cleanup. They do not override the active probabilistic-FoV sequence in
Section 4 and do not describe supported APIs.

### Historical benchmark contract

The original benchmark computes shortest Euclidean distance to
`result.VisibleBoundary` from `fov.castRays`:

- negative strictly inside the sampled visible polygon;
- positive outside;
- zero on its boundary;
- valid for finite Cartesian query points, including points outside the nominal
  FoV and points inside obstacles; and
- exact only relative to the finite sampled polygon, not ideal continuous
  visibility.

For partial FoV, the boundary order is
`observer -> first endpoint -> ... -> last endpoint -> observer`; for full FoV,
it is `first endpoint -> ... -> last endpoint -> first endpoint`.

The metric accepts finite, real, ordered, closed-or-closable, nondegenerate
boundaries. Consecutive duplicate vertices are removed within tolerance;
fewer than three unique vertices, zero area, nonfinite coordinates, degenerate
edges, and self-intersections are rejected. Full-circle ray casts with two
rays remain legal ray-casting output but are rejected as degenerate by the
metric. The scalar distance is continuous and 1-Lipschitz, although closest
features can change at corners, medial axes, and occlusion transitions.

### Historical phases 1–6: static implementation and retirement

- [x] Formalize the visible-region boundary contract, ordering, sign
  convention, duplicate handling, and invalid-geometry behavior.
- [x] Implement `metrics.signedEuclideanDistance` with direct boundary input,
  point-to-segment distance, polygon sign classification, optional diagnostics,
  and scale-aware tolerance behavior.
- [x] Implement and later retire generic Cartesian field sampling and contour
  rendering. They are not part of the current boundary-estimation workflow.
- [x] Complete the historical static metric tests and demonstration, then remove
  their field, contour, static-plot, and UI coverage with the retired APIs.

The prior historical record reports a full MATLAB suite pass on 2026-08-17 for
that static phase. That old result is not a passing rerun of the current
checkpoint after later fixes/additions.

### Historical Phase 7: interactive heading explorer

`viz.interactiveScenario` and `scripts/runInteractiveScenario.m` were removed
with the static field and contour workflow.

- [x] Provide a programmatic `uifigure`/`uiaxes` explorer with heading slider,
  degree/radian conversion, fixed observer/FoV/scenario settings, returned
  graphics handles, and invisible construction for smoke tests.
- [x] Keep a fixed square domain and axes limits while the heading changes.
- [x] Use a fast `ValueChangingFcn` preview without metric fields and a full
  `ValueChangedFcn` contour update after release.
- [x] Preserve graphics lifecycle behavior: clear/redraw safely, avoid stale
  callbacks, avoid accumulated colorbars/legends, and delegate geometry,
  distance, field, and contour work to existing package functions.
- [x] Add invisible-UI smoke coverage for controls, preview/release behavior,
  fixed limits, and repeated updates.
- [ ] Manually verify desktop slider responsiveness and record limitations.

Do not restore this UI as the primary simulation workflow. No App Designer
application, observer dragging, obstacle editing, or continuous contour update
is planned.

### Historical phases 8–9: not active

- [ ] Separate ray-count convergence studies from unrelated spatial-grid studies
  only if a future task explicitly restores a field-analysis workflow.
- [ ] Add critical-angle sampling only if a later static-geometry task
  explicitly reactivates it; retain `fov.castRays` uniform-sampling behavior.
- [ ] Add additional metric contracts only after an explicitly approved scope
  change.

These items are retained for history and are not prerequisites for the active
noise, controller-baseline, or EKF sequence.

## 9. Retired static API notes

The retired static workflow used `metrics.sampleField`,
`viz.plotMetricContours`, `viz.plotScenario`, and the interactive heading
explorer. Those APIs and their static scenario factories are no longer present.
`metrics.signedEuclideanDistance` remains supported for sampled-polygon
diagnostics and the controller baseline, with the negative-inside convention.

The moving-pair workflow is the supported entry point.
