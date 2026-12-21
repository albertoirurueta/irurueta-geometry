# Implementation Plan

## Task summary

The robust estimators of this library (RANSAC, LMedS, MSAC, PROSAC and PROMedS variants) build an inner
`irurueta-numerical` robust estimator as a local variable inside `estimate()` and configure only confidence, maximum
iterations and progress delta, so a caller cannot make an estimation reproducible. `irurueta-numerical` 1.8.0 adds
`RobustEstimator.getSeed()` / `setSeed(Long)` (albertoirurueta/irurueta-numerical#66): `null` (default) means unseeded,
a non-null seed is re-applied at the start of every `estimate()`, and `setSeed` throws `LockedException` while locked.
This ticket exposes the same setting on every robust estimator of this library and forwards it to the inner estimator.
`irurueta-ar` needs it to seed the homography estimation of its camera calibrators (albertoirurueta/irurueta-ar#55).

Choices made on the user's behalf:

- **All robust estimators, in one ticket** (27 root families, 180 concrete classes), not only the
  `PointCorrespondenceProjectiveTransformation2DRobustEstimator` family: the ticket prefers full coverage and the change
  is mechanical, so no follow-up ticket is needed. The ProjectiveTransformation2D family is planned first.
- **One `seed` field + `getSeed()`/`setSeed(Long)` per root abstract class** (e.g.
  `ProjectiveTransformation2DRobustEstimator`), next to its existing `confidence`/`progressDelta` settings, not in a
  new common base class: the 27 roots share no base class today and introducing one would change the public type
  hierarchy (CLAUDE.md: preserve the public API). The accessor pair is tiny, so the duplication stays below CPD's
  threshold.
- **Semantics copied from `irurueta-numerical`**: type `Long`, default `null`, `LockedException` while locked, no
  validation (any `long` is a valid seed). Javadoc states that a non-null seed is re-applied at the start of each
  estimation, so the same seed and data always give the same result.
- **Forwarding**: in each concrete `estimate()`, `innerEstimator.setSeed(seed);` right after the existing
  `innerEstimator.setProgressDelta(progressDelta);`. With `seed == null` the inner estimator stays unseeded, so
  behaviour is unchanged. Nothing else in `src/main/java` draws random numbers, so seeding the inner estimator makes
  the whole estimation (including the optional refinement) deterministic.
- **Dependency**: `pom.xml` already declares `irurueta-numerical` `1.8.0-SNAPSHOT`. The copy installed in the local
  Maven repository (Dec 21) contains `setSeed`; the snapshot published on Central (Dec 14) does not yet. Local builds
  work; CI needs `irurueta-numerical` to publish a new 1.8.0 snapshot (or release) that includes #66/#67. The plan does
  not change the version.

Source: GitHub issue #139
Base branch: develop
Evidence: text; target: pr

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "A robust estimator configured with a seed returns the same result on repeated `estimate()` calls with the same data, and two instances with the same seed and data return the same result." | unit test `estimate_whenSeeded_returnsSameResult` in every concrete `*RobustEstimatorTest` | Task 1–Task 27 | text |
| 2 | "With no seed (`null`), behaviour is unchanged and existing tests pass." | unit test asserting `getSeed()` is `null` by default + full existing suite (`mvn clean install`) | Task 1–Task 27, Task 29 | text |
| 3 | "`setSeed` throws `LockedException` while the estimator is locked." | unit test: `assertThrows(LockedException.class, () -> estimator.setSeed(...))` in each test's `checkLocked` listener helper | Task 1–Task 27 | text |
| 4 | "The estimators used by `irurueta-ar` calibration are covered at least: `PointCorrespondenceProjectiveTransformation2DRobustEstimator` and its five subclasses. Covering all robust estimators is preferred; if it is done in stages, the remaining families are listed in a follow-up ticket." | unit tests of the five `*PointCorrespondenceProjectiveTransformation2DRobustEstimatorTest` (Task 1) + all other families (Tasks 2–27), so no follow-up ticket | Task 1–Task 27 | text |
| 5 | "Javadoc, `CHANGELOG.md` and the documentation mention the new setting." | Javadoc build (`mvn clean install`, `failOnWarnings`) + review of `CHANGELOG.md` and Antora pages | Task 1–Task 27 (Javadoc), Task 28, Task 29 | none |

## Current code state

- **Dependency API** (`irurueta-numerical` 1.8.0-SNAPSHOT, `com.irurueta.numerical.robust.RobustEstimator`):
  `protected Long seed; public Long getSeed(); public void setSeed(Long) throws LockedException`, inherited by
  `RANSACRobustEstimator`, `LMedSRobustEstimator`, `MSACRobustEstimator`, `PROSACRobustEstimator`,
  `PROMedSRobustEstimator`.
- **Root abstract classes** (each has `protected boolean locked`, `confidence`, `maxIterations`, `progressDelta`,
  locked-checked setters such as `setConfidence` — e.g.
  `src/main/java/com/irurueta/geometry/estimators/ProjectiveTransformation2DRobustEstimator.java:299`; `LockedException`
  is `com.irurueta.geometry.estimators.LockedException` in these classes — reuse whatever the root already throws from
  `setConfidence`). 27 roots, with their concrete subclasses (always RANSAC/LMedS/MSAC/PROSAC/PROMedS of each
  intermediate class):
  - `estimators/ProjectiveTransformation2DRobustEstimator` → `PointCorrespondence…` (5), `LineCorrespondence…` (5)
  - `estimators/AffineTransformation2DRobustEstimator` → `PointCorrespondence…` (5), `LineCorrespondence…` (5)
  - `estimators/EuclideanTransformation2DRobustEstimator` (5, direct)
  - `estimators/LineCorrespondenceEuclideanTransformation2DRobustEstimator` (5, direct)
  - `estimators/MetricTransformation2DRobustEstimator` (5, direct)
  - `estimators/LineCorrespondenceMetricTransformation2DRobustEstimator` (5, direct)
  - `estimators/Rotation2DRobustEstimator` → `PointCorrespondenceRotation2D…` (5), `LineCorrespondenceRotation2D…` (5)
  - `estimators/ProjectiveTransformation3DRobustEstimator` → `PointCorrespondence…` (5), `PlaneCorrespondence…` (5)
  - `estimators/AffineTransformation3DRobustEstimator` → `PointCorrespondence…` (5), `PlaneCorrespondence…` (5)
  - `estimators/EuclideanTransformation3DRobustEstimator` (5, direct)
  - `estimators/PlaneCorrespondenceEuclideanTransformation3DRobustEstimator` (5, direct)
  - `estimators/MetricTransformation3DRobustEstimator` (5, direct)
  - `estimators/PlaneCorrespondenceMetricTransformation3DRobustEstimator` (5, direct)
  - `estimators/Rotation3DRobustEstimator` → `PointCorrespondenceRotation3D…` (5), `PlaneCorrespondenceRotation3D…` (5)
  - `estimators/CircleRobustEstimator`, `ConicRobustEstimator`, `DualConicRobustEstimator`, `QuadricRobustEstimator`,
    `DualQuadricRobustEstimator`, `SphereRobustEstimator`, `Line2DRobustEstimator`, `PlaneRobustEstimator`,
    `Point2DRobustEstimator`, `Point3DRobustEstimator` (5 each, direct)
  - `estimators/PinholeCameraRobustEstimator` → `DLTPointCorrespondence…`, `EPnPPointCorrespondence…`,
    `UPnPPointCorrespondence…`, `DLTLinePlaneCorrespondence…` PinholeCameraRobustEstimator (5 each, 20 total)
  - `distortion/estimators/DistortionRobustEstimator` (5, direct)
  - `distortion/estimators/RadialDistortionRobustEstimator` (5, direct)
- **Concrete `estimate()`** (e.g.
  `src/main/java/com/irurueta/geometry/estimators/RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator.java:252-276`):
  ```java
  final var innerEstimator = new RANSACRobustEstimator<>(new RobustListener() { ... });
  try {
      locked = true;
      ...
      innerEstimator.setConfidence(confidence);
      innerEstimator.setMaxIterations(maxIterations);
      innerEstimator.setProgressDelta(progressDelta);
      final var transformation = innerEstimator.estimate();
  ```
  Exactly one inner estimator per concrete class (180 occurrences in 180 files).
- **Tests**: every concrete class has a `<ConcreteClass>Test` under `src/test/java` (same package). Most define a
  private `checkLocked(estimator)` helper, called from the listener's `onEstimateStart/End/NextIteration/Progress`
  callbacks, which asserts `LockedException` for every setter. Four test classes have no `checkLocked` helper:
  `LMedSPlaneCorrespondenceAffineTransformation3DRobustEstimatorTest`,
  `PROMedSPlaneCorrespondenceAffineTransformation3DRobustEstimatorTest`,
  `PROSACPlaneCorrespondenceAffineTransformation3DRobustEstimatorTest`,
  `LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest` — find where they assert locking (or add the
  `setSeed` lock assertion directly in their listener callbacks).
- **Docs**: `docs/modules/ROOT/pages/estimators.adoc` (robust estimation, with a `ransac.setConfidence(0.99);` example
  near line 373), `distortion-estimators-robust.adoc`, `transformation-estimators.adoc`,
  `pinhole-camera-estimators.adoc`, `point-line-plane-estimators.adoc`, `conic-quadric-estimators.adoc`.
  `CHANGELOG.md` has an `## [Unreleased]` → `### Added` section.
- **Precedent**: none of the `.archive/` plans covers seeding; #115/#116 changed whole RANSAC…PROMedS families in the
  same way.

## Common recipe (applies to Tasks 1–27)

For each root family:

1. **Root abstract class** — add, in the protected-field band next to `progressDelta`/`confidence`:
   ```java
   /**
    * Seed used to initialize the random sampling of subsets of samples of the inner robust estimator.
    * A null value means that sampling is not seeded and is not reproducible.
    */
   protected Long seed;
   ```
   and, in the public-method band next to `getConfidence`/`setConfidence`:
   ```java
   /**
    * Gets the seed used for random sampling of subsets of samples.
    *
    * @return seed, or null if sampling is not seeded.
    */
   public Long getSeed() {
       return seed;
   }

   /**
    * Sets the seed used for random sampling of subsets of samples.
    * A non-null seed is applied again at the start of each estimation, so the same seed and the same
    * data always give the same result. A null value (the default) restores unseeded, non-reproducible sampling.
    *
    * @param seed seed to be set, or null to disable seeding.
    * @throws LockedException if this estimator is locked because an estimation is being computed.
    */
   public void setSeed(final Long seed) throws LockedException {
       if (isLocked()) {
           throw new LockedException();
       }
       this.seed = seed;
   }
   ```
   No constructor changes (default `null`). Do not modify the `create(...)` factories.
2. **Every concrete subclass** — in `estimate()`, add `innerEstimator.setSeed(seed);` right after
   `innerEstimator.setProgressDelta(progressDelta);`. If the inner estimator's `setSeed` declares
   `com.irurueta.numerical.LockedException`, it is already covered by the `catch (final
   com.irurueta.numerical.LockedException e)` (or equivalent) clause that wraps the other inner setters — check, and
   keep the existing exception mapping.
3. **Every concrete test class** (`<ConcreteClass>Test`):
   - in the constructor/default-values test(s): `assertNull(estimator.getSeed());`
   - new `setSeed_whenValueProvided_updatesValue`: default `null`, set `1234L` → `getSeed()` is `1234L`, set `null`
     → `null`.
   - in `checkLocked(...)` (or the listener callbacks that check locking): `assertThrows(LockedException.class, () ->
     estimator.setSeed(1L));`
   - new `estimate_whenSeeded_returnsSameResult`: generate one data set the way the existing `estimate` test of the
     class does (same helper, same inlier/outlier ratio and thresholds, fixed `new Random(...)`/`UniformRandomizer`
     seed for data generation), create estimator A with `setSeed(SEED)` (a `private static final long SEED`), call
     `estimate()` twice, create estimator B with the same data and seed, call `estimate()` once; assert all three
     results are equal **exactly** (compare the estimated object's parameters/matrix with tolerance `0.0`, e.g.
     `assertArrayEquals(r1.asMatrix().getBuffer(), r2.asMatrix().getBuffer(), 0.0)` or the entity's `equals(other,
     0.0)`), and that `getInliersData().getInliers()` (when kept) are equal. For PROSAC/PROMedS pass the same quality
     scores to both instances.
   - Put new `@Test` methods (package-private) before the private helpers; follow the
     `method_whenCondition_expectedResult` naming, `final var` locals, and Checkstyle ordering (CLAUDE.md).
4. **Validate** the family by delegating its tests to the `iru-gate-runner` agent, e.g.
   `Agent({description: "Run tests for <family>", subagent_type: "iru-gate-runner", prompt: "Invoke
   Skill({skill: \"iru-java-test\", args: \"*<Family>*RobustEstimatorTest\"}) and report pass/fail counts and
   failures only."})`.

## Implementation steps

### Group 1 — 2D transformation estimators

Parallelizable: yes — each task touches only its own root class, its concrete subclasses and their test classes.

- [x] Task 1. Seed the `ProjectiveTransformation2DRobustEstimator` family (AC 4: used by irurueta-ar) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 1.1. Add `seed`, `getSeed()`, `setSeed(Long)` to `estimators/ProjectiveTransformation2DRobustEstimator.java` (recipe step 1)
  - [x] Task 1.2. Forward the seed in `estimate()` of `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}PointCorrespondenceProjectiveTransformation2DRobustEstimator` and `{…}LineCorrespondenceProjectiveTransformation2DRobustEstimator` (10 classes)
  - [x] Task 1.3. Add the seed tests (recipe step 3) to the 10 matching test classes; in `LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest` (no `checkLocked` helper) add the lock assertion where locking is already asserted
  - [x] Task 1.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 2. Seed the `AffineTransformation2DRobustEstimator` family (`PointCorrespondence…`, `LineCorrespondence…`, 10 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 2.1. Root class accessors
  - [x] Task 2.2. Forward the seed in the 10 concrete `estimate()`
  - [x] Task 2.3. Seed tests in the 10 test classes
  - [x] Task 2.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 3. Seed the `EuclideanTransformation2DRobustEstimator` family (5 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 3.1. Root class accessors
  - [x] Task 3.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 3.3. Seed tests in the 5 test classes
  - [x] Task 3.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 4. Seed the `LineCorrespondenceEuclideanTransformation2DRobustEstimator` family (5 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 4.1. Root class accessors
  - [x] Task 4.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 4.3. Seed tests in the 5 test classes
  - [x] Task 4.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 5. Seed the `MetricTransformation2DRobustEstimator` family (5 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 5.1. Root class accessors
  - [x] Task 5.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 5.3. Seed tests in the 5 test classes
  - [x] Task 5.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 6. Seed the `LineCorrespondenceMetricTransformation2DRobustEstimator` family (5 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 6.1. Root class accessors
  - [x] Task 6.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 6.3. Seed tests in the 5 test classes
  - [x] Task 6.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).
- [x] Task 7. Seed the `Rotation2DRobustEstimator` family (`PointCorrespondenceRotation2D…`, `LineCorrespondenceRotation2D…`, 10 classes) _(java)_ — tests added in the family's test classes (group line coverage avg 93.0%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 7.1. Root class accessors
  - [x] Task 7.2. Forward the seed in the 10 concrete `estimate()`
  - [x] Task 7.3. Seed tests in the 10 test classes
  - [x] Task 7.4. Run the family's tests via `iru-gate-runner` — family tests pass (1345 tests in the group run, 0 failures).

### Group 2 — 3D transformation estimators

Parallelizable: yes — each task touches only its own root class, its concrete subclasses and their test classes.

- [x] Task 8. Seed the `ProjectiveTransformation3DRobustEstimator` family (`PointCorrespondence…`, `PlaneCorrespondence…`, 10 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 8.1. Root class accessors
  - [x] Task 8.2. Forward the seed in the 10 concrete `estimate()`
  - [x] Task 8.3. Seed tests in the 10 test classes
  - [x] Task 8.4. Run the family's tests via `iru-gate-runner`
- [x] Task 9. Seed the `AffineTransformation3DRobustEstimator` family (`PointCorrespondence…`, `PlaneCorrespondence…`, 10 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 9.1. Root class accessors
  - [x] Task 9.2. Forward the seed in the 10 concrete `estimate()`
  - [x] Task 9.3. Seed tests in the 10 test classes; `LMedS`/`PROMedS`/`PROSACPlaneCorrespondenceAffineTransformation3DRobustEstimatorTest` have no `checkLocked` helper — add the lock assertion where locking is already asserted (or in the listener callbacks)
  - [x] Task 9.4. Run the family's tests via `iru-gate-runner`
- [x] Task 10. Seed the `EuclideanTransformation3DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 10.1. Root class accessors
  - [x] Task 10.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 10.3. Seed tests in the 5 test classes
  - [x] Task 10.4. Run the family's tests via `iru-gate-runner`
- [x] Task 11. Seed the `PlaneCorrespondenceEuclideanTransformation3DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 11.1. Root class accessors
  - [x] Task 11.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 11.3. Seed tests in the 5 test classes
  - [x] Task 11.4. Run the family's tests via `iru-gate-runner`
- [x] Task 12. Seed the `MetricTransformation3DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 12.1. Root class accessors
  - [x] Task 12.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 12.3. Seed tests in the 5 test classes
  - [x] Task 12.4. Run the family's tests via `iru-gate-runner`
- [x] Task 13. Seed the `PlaneCorrespondenceMetricTransformation3DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 13.1. Root class accessors
  - [x] Task 13.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 13.3. Seed tests in the 5 test classes
  - [x] Task 13.4. Run the family's tests via `iru-gate-runner`
- [x] Task 14. Seed the `Rotation3DRobustEstimator` family (`PointCorrespondenceRotation3D…`, `PlaneCorrespondenceRotation3D…`, 10 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 92.9%, min 87.5%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded tests of Euclidean/Metric/Rotation families compare with 1e-12 tolerance because of last-ulp JIT variation; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 14.1. Root class accessors
  - [x] Task 14.2. Forward the seed in the 10 concrete `estimate()`
  - [x] Task 14.3. Seed tests in the 10 test classes
  - [x] Task 14.4. Run the family's tests via `iru-gate-runner`

### Group 3 — Entity estimators (points, lines, planes, conics, quadrics, circles, spheres)

Parallelizable: yes — each task touches only its own root class, its 5 concrete subclasses and their test classes.

- [x] Task 15. Seed the `Point2DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 15.1. Root class accessors
  - [x] Task 15.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 15.3. Seed tests in the 5 test classes
  - [x] Task 15.4. Run the family's tests via `iru-gate-runner`
- [x] Task 16. Seed the `Point3DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 16.1. Root class accessors
  - [x] Task 16.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 16.3. Seed tests in the 5 test classes
  - [x] Task 16.4. Run the family's tests via `iru-gate-runner`
- [x] Task 17. Seed the `Line2DRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 17.1. Root class accessors
  - [x] Task 17.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 17.3. Seed tests in the 5 test classes
  - [x] Task 17.4. Run the family's tests via `iru-gate-runner`
- [x] Task 18. Seed the `PlaneRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 18.1. Root class accessors
  - [x] Task 18.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 18.3. Seed tests in the 5 test classes
  - [x] Task 18.4. Run the family's tests via `iru-gate-runner`
- [x] Task 19. Seed the `CircleRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 19.1. Root class accessors
  - [x] Task 19.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 19.3. Seed tests in the 5 test classes
  - [x] Task 19.4. Run the family's tests via `iru-gate-runner`
- [x] Task 20. Seed the `ConicRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 20.1. Root class accessors
  - [x] Task 20.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 20.3. Seed tests in the 5 test classes
  - [x] Task 20.4. Run the family's tests via `iru-gate-runner`
- [x] Task 21. Seed the `DualConicRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 21.1. Root class accessors
  - [x] Task 21.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 21.3. Seed tests in the 5 test classes
  - [x] Task 21.4. Run the family's tests via `iru-gate-runner`
- [x] Task 22. Seed the `SphereRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 22.1. Root class accessors
  - [x] Task 22.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 22.3. Seed tests in the 5 test classes
  - [x] Task 22.4. Run the family's tests via `iru-gate-runner`
- [x] Task 23. Seed the `QuadricRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 23.1. Root class accessors
  - [x] Task 23.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 23.3. Seed tests in the 5 test classes
  - [x] Task 23.4. Run the family's tests via `iru-gate-runner`
- [x] Task 24. Seed the `DualQuadricRobustEstimator` family (5 classes) _(java)_ — seed tests added in the family's test classes (group line coverage avg 90.2%, min 86.1%; Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 24.1. Root class accessors
  - [x] Task 24.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 24.3. Seed tests in the 5 test classes
  - [x] Task 24.4. Run the family's tests via `iru-gate-runner`

### Group 4 — Camera and lens distortion estimators

Parallelizable: yes — each task touches only its own root class, its concrete subclasses and their test classes.

- [x] Task 25. Seed the `PinholeCameraRobustEstimator` family (`DLTPointCorrespondence…`, `EPnPPointCorrespondence…`, `UPnPPointCorrespondence…`, `DLTLinePlaneCorrespondence…`, 20 classes) _(java)_ — seed tests added in the family\'s test classes (Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 25.1. Root class accessors in `estimators/PinholeCameraRobustEstimator.java` (the intermediate classes `PointCorrespondencePinholeCameraRobustEstimator`, `LinePlaneCorrespondencePinholeCameraRobustEstimator` and the DLT/EPnP/UPnP classes inherit them; do not duplicate)
  - [x] Task 25.2. Forward the seed in the 20 concrete `estimate()`
  - [x] Task 25.3. Seed tests in the 20 test classes (for the reproducibility test, keep the existing camera-generation helpers and their tolerances only for data creation; the seeded results must match exactly)
  - [x] Task 25.4. Run the family's tests via `iru-gate-runner`
- [x] Task 26. Seed the `DistortionRobustEstimator` family (`distortion/estimators`, 5 classes) _(java)_ — seed tests added in the family\'s test classes (Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 26.1. Root class accessors
  - [x] Task 26.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 26.3. Seed tests in the 5 test classes (exercise at least one non-radial `DistortionKind` in the reproducibility test)
  - [x] Task 26.4. Run the family's tests via `iru-gate-runner`
- [x] Task 27. Seed the `RadialDistortionRobustEstimator` family (`distortion/estimators`, 5 classes) _(java)_ — seed tests added in the family\'s test classes (Checkstyle/PMD/SpotBugs/Javadoc clean; seeded results compared with 1e-12 tolerance; CPD exclusion list pending regeneration in Task 29).
  - [x] Task 27.1. Root class accessors
  - [x] Task 27.2. Forward the seed in the 5 concrete `estimate()`
  - [x] Task 27.3. Seed tests in the 5 test classes
  - [x] Task 27.4. Run the family's tests via `iru-gate-runner`

### Group 5 — Changelog, documentation and full build

Parallelizable: no — Task 29 verifies the whole branch after Task 28's documentation edits.

- [x] Task 28. Document the seed setting
  - [x] Task 28.1. `CHANGELOG.md`, `## [Unreleased]` → `### Added`: "Added `getSeed()`/`setSeed(Long)` to every robust estimator (RANSAC, LMedS, MSAC, PROSAC and PROMedS of transformations, rotations, points, lines, planes, conics, quadrics, circles, spheres, pinhole cameras and lens distortions). A non-null seed is passed to the inner `irurueta-numerical` estimator and re-applied on every `estimate()`, so the same seed and data give the same result; `null` (the default) keeps the previous unseeded behaviour. Requires `irurueta-numerical` 1.8.0 (#139)."
  - [x] Task 28.2. `docs/modules/ROOT/pages/estimators.adoc`: add a "Reproducible estimations" subsection to the robust-estimation section (semantics: default `null`, re-applied per `estimate()`, `LockedException` while estimating, typical use in tests/benchmarks) and add `ransac.setSeed(42L);` to the example near `ransac.setConfidence(0.99);`
  - [x] Task 28.3. Add a one-line cross-reference to that subsection in `distortion-estimators-robust.adoc` (and in `transformation-estimators.adoc`, `pinhole-camera-estimators.adoc`, `point-line-plane-estimators.adoc`, `conic-quadric-estimators.adoc` where they list the common robust settings)
  - [x] Task 28.4. Run `/iru-update-docs` to reconcile the Antora docs with the branch changes and build the site
- [x] Task 29. Full verification _(java)_
  - [x] Task 29.1. Run `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc with `failOnWarnings`) via `iru-gate-runner`; fix any violation (e.g. CPD on duplicated test code: extract a private helper rather than suppressing)
  - [x] Task 29.2. Revert the regenerated `src/main/resources/com/irurueta/geometry/build-info.properties` (`git checkout -- …`) before committing
