# Implementation Plan

## Task summary

`AbstractPnPPinholeCameraEstimator.computeWorldControlPointsAndPointConfiguration()` carries a noise floor in its
planar check because `SingularValueDecomposer` only converged to a fixed `EPS = 1e-12`:

```java
noiseFloor = SVD_NOISE_FACTOR * SingularValueDecomposer.EPS * s0 + COORDINATE_NOISE_FACTOR * coordinateNoise²
```

This caps the effective planar threshold at about `1e11` whatever `planarThreshold` is (default `1e13`), and
`setPlanarThreshold` cannot make detection stricter. irurueta-algebra 1.5.0 (already declared in `pom.xml`; blocker
irurueta-algebra#25 is closed) adds `SingularValueDecomposer.getEps()/setEps(double)` (`setEps` rejects `eps <= 0`,
NaN and `eps >= MAX_EPS = 1.0`, throws `LockedException` while decomposing). Goal: tighten the decomposer tolerance in
the PnP planar check, re-measure the SVD noise on exactly planar scenes, shrink the SVD term of the noise floor
accordingly (drop it if the ratio test alone suffices), keep the coordinate-rounding term, and restore the meaning of
`planarThreshold`.

Choices made on the user's behalf:
- Tolerance: `decomposer.setEps(SVD_EPS_FACTOR * Math.ulp(1.0))` with the factor fixed by Task 1 from measurements
  (the issue suggests "a small multiple of `Math.ulp(1.0)`"). Not exposed as public API; the public API is unchanged.
- The new SVD noise term is `SVD_NOISE_FACTOR * eps * s0` using the configured eps (not `SingularValueDecomposer.EPS`);
  the constants are derived from the Task 1 measurement with a safety margin similar to the previous (~8x).
- Other `SingularValueDecomposer` users are audited (Task 5) and only reported/changed if they carry the same
  assumption; changing their default behaviour is out of scope otherwise.
- Release / version bump is out of scope; `build-info.properties` must not be committed.

Source: GitHub issue #57
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "With the default `planarThreshold = 1e13`, exactly planar scenes are still planar, and scenes whose `s[2] / s[0]` exceeds about `1e-13` (well above the new SVD noise) are general." | Task 1, Task 2, Task 3.1, Task 3.2 |
| 2 | "`setPlanarThreshold` can again tighten detection beyond `1e11`." | Task 2.3, Task 3.3 |
| 3 | "`mvn clean install` passes, including the quality gates." | Task 6 |
| 4 | derived: the #53 regression tests (`testEstimatePlanarReturnsSolutionInFrontOfCamera`, far-from-origin planar/non-planar tests in EPnP and UPnP tests) keep passing | Task 3.4, Task 6 |
| 5 | derived: Javadoc of `planarThreshold`/`getPlanarThreshold`/`setPlanarThreshold`, `SVD_NOISE_FACTOR` comment and `CHANGELOG.md` reflect the new behaviour | Task 4 |
| 6 | derived: other `SingularValueDecomposer` users checked for similar tolerance assumptions | Task 5 |

## Current code state

- `src/main/java/com/irurueta/geometry/estimators/AbstractPnPPinholeCameraEstimator.java`
  - `INITIAL_PLANAR_THRESHOLD = 1e13` (line ~45); `SVD_NOISE_FACTOR = 10.0` and `COORDINATE_NOISE_FACTOR = 100.0`
    with comments (lines ~58-74); `planarThreshold` field and `getPlanarThreshold`/`setPlanarThreshold` Javadoc
    (lines ~155-163, ~267-310) mention the `1e11` cap via `SingularValueDecomposer#EPS`.
  - `computeWorldControlPointsAndPointConfiguration()`: centroid + covariance, `new SingularValueDecomposer(covar)`
    (line ~787), `decompose()`, then
    `Math.abs(s[2]) > Math.max(s0 / planarThreshold, noiseFloor)` -> general (4 control points), else planar (3).
  - Another `SingularValueDecomposer` use at line ~568 (control-point/alpha computation); other users in
    `geometry` and `estimators` packages (Line2D/3D, Plane, Quadric, DLT/Weighted camera estimators, transformation
    estimators, ...).
- Tests: `src/test/java/com/irurueta/geometry/estimators/EPnPPointCorrespondencePinholeCameraEstimatorTest.java`
  (`testEstimatePlanarReturnsSolutionInFrontOfCamera`, far-from-origin planar/non-planar tests) and the UPnP
  equivalent; default-threshold assertions (`1e13`) and `testGetSetPlanarThreshold` in EPnP/UPnP/robust tests.
  Test naming must follow `methodBeingTested_whenCondition_expectedResult` per CLAUDE.md for new tests.
- Precedent: `.archive/implementation_plan_53.md` (introduced the noise floor; measure first, then implement).
- Docs: `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`, `whats-new.adoc`; `CHANGELOG.md` `[Unreleased]`.
- Stack: Java 21, Maven, java-library; key `java`.

## Implementation steps

### Group 1 (Parallelizable: yes — single task)

- [x] Task 1. Measure the SVD noise with a tighter tolerance _(java)_
  - Note: measured with a throw-away program outside the repo (48,000 exactly planar scenes: 8 shifts 0..1e6 x 6 spreads 0.01..100 x 1000 seeds, half axis-aligned planes, half random orientation; 189,000 extra general/degenerate matrices for convergence). decompose() converged within the default 30 iterations in every case for k = 1, 2, 4, 16, 64 (0 failures). Max s[2]/s[0] on shift 0 (pure SVD noise): k=1 1.5 ulp, k=2 2.2, k=4 4.9, k=8 7.8, k=16 15.2, k=64 64.5 (ulp = Math.ulp(1.0)), i.e. about 1.2*eps*s0 with eps = k*ulp. Overall max (dominated by coordinate rounding at shift 1e6): 68 ulp = 1.5e-14; max of s2/(k*ulp*s0 + (ulp*scale)^2) = 11.8 (k=1), 7.8 (k=4), 3.3 (k=16). Chosen: SVD_EPS_FACTOR k = 4 (eps = 4*Math.ulp(1.0) = 8.9e-16); SVD_NOISE_FACTOR = 10 (margin ~8 over 1.22) and COORDINATE_NOISE_FACTOR = 100 unchanged; SVD floor becomes 10*eps*s0 = 8.9e-15*s0, below s0/1e13, so the ratio test governs for the default threshold.
  - [x] Task 1.1. Write a throw-away measurement (scratchpad/test, not committed) replicating the #53 methodology:
    48,000 exactly planar scenes, shifts 0 to 1e6, spreads 0.01 to 100; compute the covariance as the estimator does,
    decompose with `setEps(k * Math.ulp(1.0))` for k in {1, 4, 16, ...} and record the maximum `s[2] / s[0]`
    (and that `decompose()` converges within max iterations).
  - [x] Task 1.2. Pick the factor `k` giving reliable convergence and the smallest noise; record the measured maximum
    ratio and the chosen constants in the plan's progress note and in the constant comments.

### Group 2 (Parallelizable: no — Task 3 tests depend on the implementation of Task 2)

- [x] Task 2. Use the tighter tolerance in the planar check _(java)_
  - Note: AbstractPnPPinholeCameraEstimator now calls decomposer.setEps(4 * ulp(1.0)) (LockedException propagates as AlgebraException like before) and the SVD noise term uses the configured eps; thresholds 1e13/1e14 take effect (verified by new tests). mvn clean install: BUILD SUCCESS, 0 Checkstyle/PMD/CPD/SpotBugs violations, class line coverage 95.9%, branch 91.7%.
  - [x] Task 2.1. In `AbstractPnPPinholeCameraEstimator.computeWorldControlPointsAndPointConfiguration()` call
    `decomposer.setEps(...)` (handle `LockedException`/`IllegalArgumentException` consistently with the existing
    exception handling) before `decompose()`.
  - [x] Task 2.2. Replace the SVD term of `noiseFloor` with one based on the configured eps (or drop it if Task 1
    shows the ratio test suffices), keeping `COORDINATE_NOISE_FACTOR * coordinateNoise²`; update `SVD_NOISE_FACTOR`
    and its comment.
  - [x] Task 2.3. Confirm `planarThreshold` values above `1e11` (e.g. `1e13`, `1e14`) now take effect.
- [x] Task 3. Tests _(java)_
  - Note: added estimate_whenCloudIsSlightlyNonPlanar_isDetectedAsGeneral and setPlanarThreshold_whenTightenedBeyondOldNoiseFloor_rejectsCloudPreviouslyPlanar to EPnP and UPnP tests (fail on old code, pass now); full suite 4198 tests green.
  - [x] Task 3.1. Add to the EPnP estimator test a slightly non-planar cloud (out-of-plane variance between `1e-13`
    and `1e-11` relative to `s[0]`) detected as general with the default threshold, e.g.
    `estimate_whenCloudIsSlightlyNonPlanar_isDetectedAsGeneral`.
  - [x] Task 3.2. Add the same check for UPnP.
  - [x] Task 3.3. Add a test that `setPlanarThreshold` tightened beyond `1e11` rejects a cloud that the old floor
    would have classified as planar.
  - [x] Task 3.4. Keep #53 tests passing unchanged; run them via the `iru-gate-runner` agent
    (`iru-java-test` with selector `EPnP*Test,UPnP*Test`).

### Group 3 (Parallelizable: yes)

- [x] Task 4. Documentation _(java)_
  - Note: Javadoc in AbstractPnPPinholeCameraEstimator, CHANGELOG.md [Unreleased] (#57), whats-new.adoc and pinhole-camera-estimators.adoc updated; mvn verify (EPnP/UPnP tests + Checkstyle/PMD/CPD/SpotBugs) green.
  - [x] Task 4.1. Update Javadoc of the `planarThreshold` field, `getPlanarThreshold` and `setPlanarThreshold`
    (remove the `1e11` cap statement).
  - [x] Task 4.2. Add a `CHANGELOG.md` `[Unreleased]` entry referencing #57, and update `whats-new.adoc` /
    `pinhole-camera-estimators.adoc` if they describe planar detection (via `iru-update-docs`).
- [x] Task 5. Audit other `SingularValueDecomposer` users _(java)_
  - Note: no defect evident, no production code changed; findings listed in the group report.
  - [x] Task 5.1. Review each production use for assumptions tied to `EPS = 1e-12` (rank/null-space decisions);
    change only where a defect is evident, otherwise list findings in the final report (and propose follow-up
    issues). Report any missing dependency feature to be filed in irurueta-algebra.

### Group 4 (Parallelizable: yes — single task)

- [x] Task 6. Quality gates
  - [x] Task 6.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs) via `iru-gate-runner`; coverage >= 80%
    on touched code.
  - [x] Task 6.2. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
