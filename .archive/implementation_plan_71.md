# Implementation Plan

## Task summary

Review the sibling 2D-transformation robust estimator test classes for the outlier-near-threshold flakiness fixed in
`RANSACEuclideanTransformation2DRobustEstimatorTest` (#70), measure each one, and fix the ones that fail.

Mechanism (from #70): each `estimate_*` test turns `PERCENTAGE_OUTLIER` (20%) of exact correspondences into outliers by
adding Gaussian error (`STD_ERROR = 100`) and asserts the robust estimate reproduces the exact data within
`ABSOLUTE_ERROR`. When an outlier lands only slightly above (or inside) the estimator's threshold, a slightly wrong
model can score better than the exact one. The estimator is right; the test assumption is wrong.

Scope: the 29 sibling classes `{RANSAC, MSAC, PROSAC, LMedS, PROMedS} x {Euclidean, Metric, PointCorrespondenceAffine,
LineCorrespondenceAffine, PointCorrespondenceProjective, LineCorrespondenceProjective}` + `Transformation2DRobustEstimatorTest`,
minus `RANSACEuclidean` (already fixed). 3D estimators are out of scope unless the review finds the same pattern.
No production code changes.

Choices made on the user's behalf:
- **Measure first, fix only what fails** (acceptance criteria). Measurement = temporarily replacing `@Test` by
  `@RepeatedTest(N)` on the `estimate_*` tests (the technique used in #70), then reverting. Each class's observed
  failure count/rate is recorded and goes into the PR description.
- **Fix = the #70 pattern**: resample outliers until their error norm is at least `MIN_OUTLIER_ERROR`
  (`10 * THRESHOLD` for the `THRESHOLD = 1.0` classes). Unlike #70 (private copy in one class), this plan puts the
  resampling in **one shared test helper** (`OutlierErrorGenerator`), because up to 29 private copies would be
  duplicated code (CPD) and must support 2 error components (points) and 3 (lines: `errorA/B/C`). `RANSACEuclidean...` is left
  untouched (its private helper stays; migrating it is out of scope).
- **Classes with `THRESHOLD = 1e-6`** (Line-Affine, both Projective types): `10 * THRESHOLD = 1e-5` is negligible against
  `STD_ERROR = 100`, so that margin cannot fix a near-threshold capture (it would only be hit with probability ~1e-12). If
  one of these classes fails, Task 9/the fix task must first diagnose the cause (dataset inspection: captured outlier vs.
  ill-conditioned dataset vs. tolerance) and pick a margin or assertion fix that is justified in the PR; do not apply
  the `10 * THRESHOLD` margin blindly. Likewise `LMedS`/`PROMedS` use `STOP_THRESHOLD` (no inlier threshold): use the
  margin of the matching `THRESHOLD`-based classes only if measurement shows failures.
- Measurement is **not parallelizable**: concurrent Maven runs share `target/`.

Source: GitHub issue #71
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Each sibling class is measured with its own random setup (a few thousand datasets, or temporary `@RepeatedTest` repetitions), and the observed failure rate is recorded in the PR." | Task 3-8, Task 9 |
| 2 | "Classes with a non-zero rate get the same test-only fix chosen in #70 (outliers clearly separated from the threshold band), re-measured with 0 failures afterwards." | Task 10-14 (diagnosis showed precision/conditioning, not outlier capture; user chose a test-data/tolerance fix instead; PROSACEuclidean, PROMedSLineCorrespondenceAffine and PROMedSPointCorrespondenceProjective re-measured with 0 failures; MSACPointCorrespondenceAffine measured, not fixed, per the user-approved Task 12.3 fallback) |
| 3 | "Classes with no observed failures are listed as checked and left unchanged." | Task 9, Task 16 |
| 4 | "No production code changes; `mvn clean install` stays green; `CHANGELOG.md` gets a `### Fixed` entry." | Task 16, Task 17 |

## Current code state

- Test directory: `src/test/java/com/irurueta/geometry/estimators/`. Classes are named
  `<Method><Transformation>Transformation2DRobustEstimatorTest.java` with method in {`RANSAC`, `MSAC`, `PROSAC`, `LMedS`,
  `PROMedS`} and transformation in {`Euclidean`, `Metric`, `PointCorrespondenceAffine`, `LineCorrespondenceAffine`,
  `PointCorrespondenceProjective`, `LineCorrespondenceProjective`}.
- Constants per class: `THRESHOLD = 1.0` (Euclidean, Metric, PointCorrespondenceAffine; RANSAC/MSAC/PROSAC/PROMedS) or
  `1e-6` (LineCorrespondenceAffine and both Projective types); LMedS uses `STOP_THRESHOLD` (`1e-3` or `1e-6`);
  `STD_ERROR = 100.0`, `PERCENTAGE_OUTLIER = 20`, `ABSOLUTE_ERROR` `1e-6` (Projective Point: `5e-6`).
- Outlier generation sites (count of `errorRandomizer.nextDouble()` per class, same in all 5 methods of a transformation):
  Euclidean 8 (RANSAC already fixed: 2 left in the helper), Metric 8, PointCorrespondenceAffine 4,
  LineCorrespondenceAffine 6, PointCorrespondenceProjective 4, LineCorrespondenceProjective 6.
  Points: 2 errors per outlier (`errorX`, `errorY`, added to `InhomogeneousPoint2D`); lines: 3 errors per outlier
  (`errorA`, `errorB`, `errorC`, added to `Line2D` coefficients). Each class has several `estimate_*` tests (with/without
  refinement, with/without colinear retry loops).
- Precedent (#70, commit 4df0f108): `RANSACEuclideanTransformation2DRobustEstimatorTest` has
  `private static final double MIN_OUTLIER_ERROR = 10.0 * THRESHOLD;` and a private static
  `generateOutlierError(GaussianRandomizer)` that redraws until `Math.hypot(errorX, errorY) >= MIN_OUTLIER_ERROR`,
  used in its four `estimate_*` tests. See `.archive/implementation_plan_70.md`, also `_34`, `_68`.
- Conventions (`CLAUDE.md`): `final var` locals; member order by visibility (private helpers/constants after package-private
  tests; Checkstyle enforced); test names `method_whenCondition_expectedResult`; package-private test-source methods must follow
  that pattern, so the shared helper class exposes a `public static` method (plain camelCase). `cpd-exclusions.txt` tolerates only
  listed duplicated class sets, so avoid adding new duplication.
- Project type: java-library, Maven (no wrapper), Java 21, JUnit 5. Language key: `java`.
  Never commit `src/main/resources/com/irurueta/geometry/build-info.properties` changes.
- `CHANGELOG.md`: `## [Unreleased]` -> `### Fixed`; #34/#68/#70 entries set the wording style.

## Implementation steps

### Group 1 (Parallelizable: yes — two independent new files)

- [x] Task 1. Add the shared outlier error helper _(java)_ — implemented (`OutlierErrorGenerator.java`); tested by `OutlierErrorGeneratorTest` (all lines/branches exercised; test-source class, not in JaCoCo report); `mvn clean install` green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create `src/test/java/com/irurueta/geometry/estimators/OutlierErrorGenerator.java`: a
    `public final class` with a private constructor, license header, class Javadoc explaining why outliers must be
    well separated from the consensus band, and
    `public static double[] generateOutlierError(final GaussianRandomizer errorRandomizer, final int size, final double minNorm)`
    that draws `size` Gaussian errors until the Euclidean norm of the vector is `>= minNorm` and returns it. Validate
    `size > 0` and `minNorm >= 0` (`IllegalArgumentException`). Javadoc: terminates quickly since `STD_ERROR >> minNorm`.
- [x] Task 2. Test the helper _(java)_ — `OutlierErrorGeneratorTest` (4 tests, passing; 10000 draws per size); full suite 4206 tests green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create `OutlierErrorGeneratorTest` (names `generateOutlierError_whenSizeIsTwo_returnsErrorWithNormAtLeastMinimum`,
    `generateOutlierError_whenSizeIsThree_...`, `generateOutlierError_whenSizeIsInvalid_throwsIllegalArgumentException`,
    `generateOutlierError_whenMinNormIsNegative_throwsIllegalArgumentException`), using a seeded-free `GaussianRandomizer`
    with `STD_ERROR = 100`, over many draws.

### Group 2 (Parallelizable: no — every task runs Maven, and concurrent runs share `target/`)

Measurement protocol for Tasks 3-8, applied to each of the 5 classes (RANSAC, MSAC, PROSAC, LMedS, PROMedS) of the task's
transformation (skip `RANSACEuclidean...`, already fixed):
1. Temporarily replace `@Test` by `@RepeatedTest(1000)` on every `estimate_*` test of the class (add the
   `org.junit.jupiter.params`/`api.RepeatedTest` import). Do not change anything else.
2. Run the class via the `iru-gate-runner` agent (`Skill: iru-java-test`, selector = class name); read failures from the
   JUnit XML. Record per class: total repetitions, failures, failing test names, and the first failing assertion (file:line).
3. Revert the annotations and imports (`git diff` on the class must be empty). If a class shows failures, keep the
   failing assertion/seed context in the task's note for Group 3.

- [x] Task 3. Measure the Euclidean classes (MSAC, PROSAC, LMedS, PROMedS) _(java)_ — 4000 reps each (4 tests x 1000). MSAC/LMedS/PROMedS: 0 failures. PROSAC: 2/4000, both in `estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate` at `PROSACEuclideanTransformation2DRobustEstimatorTest.java:1301` (`assertArrayEquals(translation, translation2, ABSOLUTE_ERROR)`; translation off by ~3.3e-6 while rotation passed its 1e-6 guard). Annotations reverted, empty diff.
- [x] Task 4. Measure the Metric classes (RANSAC, MSAC, PROSAC, LMedS, PROMedS) _(java)_ — 4000 reps each, 0 failures in all 5. Annotations reverted, empty diff.
- [x] Task 5. Measure the PointCorrespondenceAffine classes (5) _(java)_ — 2000 reps each. RANSAC/PROSAC/LMedS/PROMedS: 0 failures. MSAC: 1/2000 in `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` (repetition 659) at `MSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest.java:464` (point distance `1.019e-6` vs `ABSOLUTE_ERROR = 1e-6`; TIMES = 100, so 1 in 100000 datasets). Annotations reverted, empty diff.
- [x] Task 6. Measure the LineCorrespondenceAffine classes (5) _(java)_ — 2000 reps each. RANSAC/MSAC/PROSAC/LMedS: 0 failures. PROMedS: 1/2000 in `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` (repetition 588) at `PROMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest.java:636` (line residual `4.108e-4` vs `ABSOLUTE_ERROR = 1e-6`; TIMES = 100). Annotations reverted, empty diff.
- [x] Task 7. Measure the PointCorrespondenceProjective classes (5) _(java)_ — 2000 reps each. RANSAC/MSAC/PROSAC/LMedS: 0 failures. PROMedS: 1/2000 in `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` (repetition 834) at `PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest.java:640` (point distance `1.0456e-5` vs `ABSOLUTE_ERROR = 1e-5` in this class, not 5e-6; no TIMES loop, 1 dataset per repetition). Annotations reverted, empty diff.
- [x] Task 8. Measure the LineCorrespondenceProjective classes (5) _(java)_ — 2000 reps each, 0 failures in all 5. Annotations reverted, empty diff.
- [x] Task 9. Consolidate the measurement results (untagged) — see `## Measurement results`.
  - [x] Task 9.1. Build a table `class | repetitions | failures | rate | verdict (fix / no change)` for all 29 classes (plus the
    already-fixed RANSACEuclidean row noted as such) and append it under a `## Measurement results` heading at the end of this
    plan; it is the source for the PR description.
  - [x] Task 9.2. For each class with failures, state the diagnosed cause (outlier captured near threshold vs. other) and the
    margin to use. For `1e-6`-threshold classes and LMedS/PROMedS, follow the Task summary rule (diagnose before applying
    `10 * THRESHOLD`). Tasks 10-15 apply only to the classes marked "fix"; if none fail, mark Tasks 10-15 as `[x]` with a note
    "no failing classes".

### Group 3 (Parallelizable: no — re-measurement runs Maven; each task edits files disjoint from the others)

For each class marked "fix" in Task 9, in the task of its transformation:
- add `private static final double MIN_OUTLIER_ERROR = <margin>;` (private constants band, with a comment explaining why) and
  replace every `errorRandomizer.nextDouble()` outlier error group in the `estimate_*` tests by
  `final var error = OutlierErrorGenerator.generateOutlierError(errorRandomizer, <2 for points | 3 for lines>, MIN_OUTLIER_ERROR);`
  using `error[0]`, `error[1]`(, `error[2]`) — keep retry loops for degenerate draws untouched;
- confirm no outlier site remains (`grep -n "errorRandomizer.nextDouble"` shows none in the changed tests);
- re-measure with the Group 2 protocol (use `@RepeatedTest(1000)` or more if the original rate was low enough that 1000
  runs would not be convincing: pick N so that the expected failures before the fix would have been >= 5), expect 0
  failures, then revert the temporary annotation; record the result in the Measurement results table.

**Decision (user, after the blocked run): fix test data conditioning and tolerances, not outlier margins.**
The outlier-margin edits did not change the failure rates, so they are reverted. For each class below, prefer
conditioning the generated data (reject ill-conditioned random transforms / degenerate geometry and redraw, the same way
the tests already retry degenerate draws) over loosening tolerances; loosen a tolerance only when the residual error is
inherent to an unrefined minimal solve, with a comment justifying the new value. Re-measure each changed test with
`@RepeatedTest(5000)` (2500 for the PROSACEuclidean colinear-refined test), expect 0 failures, revert the annotation, and
update the Measurement results table (add a "after fix" column or rows).

- [x] Task 10. Fix PROSACEuclidean _(java)_ — translation retry guard added in `PROSACEuclideanTransformation2DRobustEstimatorTest.java`; re-measured 0 failures; group validation passed (`mvn clean install`: 4202 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0 issues; license header compliant; test-only change, no production coverage impact).
  - [x] Task 10.1. Revert the outlier-margin edits in `PROSACEuclideanTransformation2DRobustEstimatorTest.java`
    (`git checkout --` the file). — reverted.
  - [x] Task 10.2. Diagnose `estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate` (translation off
    up to ~3e-4, rotation within 1e-6): check the hypothesis that colinear points generated with `homW` near 0 lie far from
    the origin and amplify sub-1e-6 rotation error into translation. If confirmed, keep the generated points well
    conditioned (e.g. draw `homW` with `|homW|` bounded away from 0, or bound point magnitude). If not, add a translation
    retry guard mirroring the existing rotation guard in the same test. State which in a code comment. — hypothesis
    not confirmed (standalone harness, 3000 datasets each: original data 19-21 translation failures; |homW| >= 10, i.e.
    points near the origin, 25 failures; failing datasets have inlier centroids ~0.1-40 from the origin, translation
    errors up to 1e5 x the rotation error, and no outlier with error below THRESHOLD), so a translation retry guard
    mirroring the rotation guard was added, with a comment stating why.
  - [x] Task 10.3. Re-measure (2500 reps on that test, 1000 on the other `estimate_*` tests), 0 failures. — 5500
    repetitions, 0 failures (see Measurement results); temporary annotations reverted.
- [x] Task 11. Fix Metric classes marked "fix" _(java)_ — no failing classes (all 5 Metric classes 0/4000).
- [x] Task 12. Fix MSACPointCorrespondenceAffine _(java)_ — measured, not fixed: the test file is reverted to its committed state (no change kept). See the Measurement results row.
  - [x] Task 12.1. Revert the outlier-margin edits in `MSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest.java`. — reverted (file back at its committed state).
  - [x] Task 12.2. **Decision (user): relative tolerance.** In
    `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` only, replace the absolute check
    `assertEquals(0.0, p1.distanceTo(p2), ABSOLUTE_ERROR)` by a relative one: allowed distance =
    `RELATIVE_ERROR * max(1.0, <magnitude of the expected output point>)` (and, for any matrix/parameter assertions in that
    test, relative to the norm of the expected value, e.g. `Utils.normF`). Add `private static final double RELATIVE_ERROR`
    with a comment justifying it (unrefined minimal-solve rounding scales with the coordinates' magnitude). Pick the value
    from a quick diagnostic over the scratchpad logs/harness: compute the observed relative errors of the earlier failures
    (1.04e-6..4.79e-6, 1.22e-5, 2.71e-4) and of a large sample; keep it tight (well below THRESHOLD-scale), never just
    large enough to swallow 2.71e-4 absolute unless that case is also small relative to its point magnitude.
    Cond(A) redraw may be combined if it measurably helps. Previous attempts (not kept): cond(A) <= 100 redraw 8/5000,
    `LARGE_ABSOLUTE_ERROR = 1e-5` 2/5000. — tried `RELATIVE_ERROR = 1e-6` (allowed distance = `1e-6 * max(1, |expected
    point|)`). The standalone harness replicating the test (4,000,000 datasets) shows two separate groups. (a) Rounding of the
    exact-inlier minimal solve: relative error at most 2.9e-7 (absolute up to ~9.4e-6; this covers the earlier 1.04e-6..4.79e-6
    failures). (b) A contaminated-model tail, 8 of 4M datasets (~2e-6 per dataset, ~2e-4 per 100-dataset test run): relative
    1.7e-6..0.28, absolute 8.5e-5..1.3 (THRESHOLD scale; the earlier 1.22e-5 and 2.71e-4 failures). This tail is an
    unrefined estimate accepted with an outlier inside the threshold. Its cond(A) is small (1.4..15, one 963), so a cond(A)
    redraw does not help, and no tight relative tolerance can absorb it.
  - [x] Task 12.3. Re-measure (5000 reps on that test), 0 failures. **If failures remain** (or a justified tight relative
    tolerance cannot be found), revert the file to its committed state, record the class as "measured, not fixed" in the
    Measurement results table with the attempts and their rates, check Task 12 with that note, and continue to Group 4
    (do not stop the run for this class again). — `RELATIVE_ERROR = 1e-6`: 5000 reps, 1 failure (distance 0.0349, a
    group (b) case). Fallback taken: file reverted (`git checkout --`), temporary `@RepeatedTest` gone with it, recorded as
    "measured, not fixed".
- [x] Task 13. Fix PROMedSLineCorrespondenceAffine _(java)_ — cond(A) <= 100 redraw and `STOP_THRESHOLD = 1e-12` in `PROMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest.java`; re-measured 0 failures; group validation passed (`mvn clean install`: 4202 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0 issues; license header compliant; test-only change, no production coverage impact).
  - [x] Task 13.1. In `PROMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest.java` redraw the random affine
    transform while its condition number is above 100 (`SingularValueDecomposer.getConditionNumber()`), and use a separate
    `STOP_THRESHOLD = 1e-12` for the estimator's stop threshold (keep `ABSOLUTE_ERROR` for assertions). Comment both with
    the diagnosis (the `1 - |cos|` residual grows quadratically with the angle, so a 1e-6 stop threshold accepts slightly
    wrong models; all observed failures had cond >= 192). Standalone harness: 0/5M datasets.
  - [x] Task 13.2. Re-measure (5000 reps on the failing test), 0 failures. — `@RepeatedTest(5000)` on `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`: 5000 reps, 0 failures (see Measurement results); temporary annotation reverted.
- [x] Task 14. Fix PROMedSPointCorrespondenceProjective _(java)_ — `STOP_THRESHOLD = 1e-12` for the non-refined test in `PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest.java`; re-measured 0 failures; group validation passed (`mvn clean install`: 4202 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0 issues; license header compliant; test-only change, no production coverage impact).
  - [x] Task 14.1. For `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` (deviation 1.0456e-5 vs
    `ABSOLUTE_ERROR = 1e-5`, rounding of an unrefined 4-point projective solve): first try rejecting ill-conditioned random
    projective transforms (condition number above a threshold chosen from a quick diagnostic, redraw), and/or the stop
    threshold change of Task 13 if the diagnosis shows the stop threshold is the cause. If failures remain, use a dedicated,
    commented tolerance for the unrefined estimate in that test only. — diagnosis (standalone harness, 100000 datasets):
    the stop threshold is the cause, not conditioning; with 1e-6, deviation median 8e-10, p99 2.8e-6, max 9.5e-6 in every
    cond(A) bucket (1..>100, no correlation); with 1e-12, max 2.5e-10. So only a separate commented `STOP_THRESHOLD = 1e-12`
    was used in that test (no condition-number redraw, `ABSOLUTE_ERROR` unchanged).
  - [x] Task 14.2. Re-measure (5000 reps on that test), 0 failures. — `@RepeatedTest(5000)`: 5000 reps, 0 failures (see Measurement results); temporary annotation reverted.
- [x] Task 15. Fix LineCorrespondenceProjective classes marked "fix" _(java)_ — no failing classes (all 5 classes 0/2000).
- [x] Task 18. Remove the unused shared helper _(java)_ — removed (moved to the session scratchpad, never committed); no remaining references in src/.
  - [x] Task 18.1. If no test uses `OutlierErrorGenerator` after Tasks 10-14, delete `OutlierErrorGenerator.java` and
    `OutlierErrorGeneratorTest.java` (they were never committed).

### Group 4 (Parallelizable: no — final verification of the whole change; changelog is trivially independent but kept last)

- [x] Task 16. Verify the build _(java)_ — `mvn clean install` BUILD SUCCESS: 4202 tests, 0 failures/errors/skipped; Checkstyle 0, PMD 0, CPD 0, SpotBugs 0. No code written (verification only).
  - [x] Task 16.1. (verified: only the 3 expected test files + CHANGELOG.md changed, no RepeatedTest, src/main untouched) `git diff --stat` shows only test files, `CHANGELOG.md`, and (if fixes were needed) no `@RepeatedTest` left
    (`grep -rn RepeatedTest src/test/java/com/irurueta/geometry/estimators/*Transformation2DRobustEstimatorTest.java` is empty);
    no file under `src/main` changed.
  - [x] Task 16.2. Run `mvn clean install` via the `iru-gate-runner` agent (tests, Checkstyle, PMD, CPD, SpotBugs green),
    then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
- [x] Task 17. Changelog (untagged) — #71 entry added under `## [Unreleased]` -> `### Fixed` after the #70 bullet; timestamp-only `.secrets.baseline` change reverted.
  - [x] Task 17.1. Add an entry under `## [Unreleased]` -> `### Fixed` in `CHANGELOG.md` referencing #71: the 4 classes fixed by
    conditioning the generated data / tolerances (not by outlier margins), and that the other 25 siblings were measured with
    no failures, wording in the style of the #70 entry.
  - [x] Task 17.2. Revert the timestamp-only change in `.secrets.baseline` if it is the only change there.

## Measurement results

Protocol: `@RepeatedTest(1000)` on every `estimate_*` test (reverted afterwards), run with
`mvn test -Dquality.skip=true -Dtest=...`, failures read from the Surefire JUnit XML. "Repetitions" = test-method
repetitions (number of `estimate_*` tests x 1000); most tests also loop `TIMES` datasets internally (10 or 100), so the
dataset-level rate is lower than the repetition rate shown. Thresholds: `THRESHOLD = 1.0` for Euclidean, Metric and
PointCorrespondenceAffine; `1e-6` for LineCorrespondenceAffine and both Projective types (LMedS/PROMedS: stop threshold).

| Class | Repetitions | Failures | Rate | Verdict |
|---|---|---|---|---|
| RANSACEuclideanTransformation2DRobustEstimatorTest | - | - | - | already fixed in #70 (not re-measured) |
| MSACEuclideanTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| PROSACEuclideanTransformation2DRobustEstimatorTest | 4000 | 2 | 0.05% | fix; after fix (Task 10, translation retry guard): 5500 reps (colinear-refined 2500, other 3 `estimate_*` 1000 each), 0 failures |
| LMedSEuclideanTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| PROMedSEuclideanTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| RANSACMetricTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| MSACMetricTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| PROSACMetricTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| LMedSMetricTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| PROMedSMetricTransformation2DRobustEstimatorTest | 4000 | 0 | 0 | no change |
| RANSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| MSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 1 | 0.05% | fix (margin, then re-check); Task 12 attempts on `estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate` (5000 reps each, not kept): cond(A) <= 100 redraw -> 8 failures (1.05e-6..2.39e-6 vs 1e-6); dedicated 1e-5 tolerance -> 2 failures (1.22e-5, 2.71e-4). `RELATIVE_ERROR = 1e-6` (relative to the expected point magnitude) -> 1 failure (distance 0.0349). **Measured, not fixed**: rounding error is relative <= 2.9e-7 (4M-dataset harness), but a ~2e-6/dataset tail of contaminated unrefined estimates (outlier within THRESHOLD; abs up to 1.3) cannot be covered by a tight tolerance or a cond(A) redraw. File left at its committed state |
| PROSACPointCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| LMedSPointCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROMedSPointCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| RANSACLineCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| MSACLineCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROSACLineCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| LMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROMedSLineCorrespondenceAffineTransformation2DRobustEstimatorTest | 2000 | 1 | 0.05% | fix; after fix (Task 13, cond(A) <= 100 redraw + `STOP_THRESHOLD = 1e-12`): 5000 reps (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`), 0 failures |
| RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| MSACPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 1 | 0.05% | fix (diagnose first; tolerance, not outlier margin); after fix (Task 14, `STOP_THRESHOLD = 1e-12`): 5000 reps (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`), 0 failures |
| RANSACLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| MSACLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROSACLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| LMedSLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| PROMedSLineCorrespondenceProjectiveTransformation2DRobustEstimatorTest | 2000 | 0 | 0 | no change |
| Transformation2DRobustEstimatorTest | - | - | - | class does not exist; the abstract-factory tests (`EuclideanTransformation2DRobustEstimatorTest`, `MetricTransformation2DRobustEstimatorTest`, `PointCorrespondenceAffine...`, `LineCorrespondenceAffine...`, `PointCorrespondenceProjective...`, `LineCorrespondenceProjective...`, `AffineTransformation2DRobustEstimatorTest`, `ProjectiveTransformation2DRobustEstimatorTest`) have no `estimate_*` tests: no change |

The 29 measured classes are the 6 x 5 matrix minus `RANSACEuclidean`.

### Diagnosis of the failing classes (Task 9.2)

- **PROSACEuclidean** (`estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate`, line 1301, 2 failures):
  rotation passed its 1e-6 retry guard, translation off by ~3.3e-6. Cause: outlier captured inside the `THRESHOLD = 1.0`
  consensus band and then included in the refinement (least squares over inliers), which pulls the translation by
  ~error/N. Same mechanism as #70. Margin: `MIN_OUTLIER_ERROR = 10 * THRESHOLD` (= 10), 2 error components.
- **MSACPointCorrespondenceAffine** (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`, line 464, 1 failure,
  1 in ~100000 datasets): deviation `1.019e-6`, just above `ABSOLUTE_ERROR = 1e-6`. A sample containing an outlier would shift
  the model by the outlier's error (O(1..100)), so the selected model is an all-inlier minimal sample whose solve carries
  ~1e-6 rounding error; MSAC's truncated cost can prefer such a slightly perturbed sample when an outlier lies inside the
  band (probability ~5e-5 per outlier with `STD_ERROR = 100`, i.e. ~1% of datasets). Margin: `10 * THRESHOLD` (= 10), 2
  components, which removes in-band outliers from the cost; if re-measurement still fails, the residual cause is the
  minimal-solve precision and the tolerance must be revisited instead.
- **PROMedSLineCorrespondenceAffine** (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`, line 636, 1 failure):
  line residual `4.1e-4` vs `1e-6`. The line residual is `1 - |cos|` between normalised coefficient vectors, so how close an
  outlier is to the band depends on the error component orthogonal to the line vector (coefficients ~1e3, error std 100), not
  on the error norm: the norm margin `10 * THRESHOLD = 1e-5` is ineffective. Cause not determined from a single failure
  (candidates: an outlier nearly parallel to its exact line in the minimal sample combined with the stop-threshold early
  exit, or an ill-conditioned minimal sample). Group 3 must reproduce with diagnostics before choosing a fix; if it is a
  captured outlier, resample until `getResidual(outputLine, outputLineWithError)` is well above the threshold (residual-based
  margin, which `OutlierErrorGenerator` does not provide) rather than using a norm margin.
- **PROMedSPointCorrespondenceProjective** (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`, line 640,
  1 failure, 1 in 1000 datasets): deviation `1.0456e-5` vs this class's `ABSOLUTE_ERROR = 1e-5`. An outlier would need an
  error ~1e-5 to cause this (probability ~1e-14 with `STD_ERROR = 100`), so it is not an outlier capture: it is the rounding
  error of a non-refined 4-point projective solve on an ill-conditioned sample. The `10 * THRESHOLD` margin would not help;
  the fix (if any) is on the tolerance/assertion, to be justified in the PR after diagnosis.
- Tasks 11 (Metric) and 15 (LineCorrespondenceProjective) have no failing classes. Tasks 10, 12, 13 and 14 apply to
  PROSACEuclidean, MSACPointCorrespondenceAffine, PROMedSLineCorrespondenceAffine and PROMedSPointCorrespondenceProjective
  respectively. For re-measurement, each failing test failed ~1/1000 of its own repetitions (PROSACEuclidean colinear-refined:
  2/1000), so the Group 3 rule (expected >= 5 failures before the fix) needs ~`@RepeatedTest(5000)` on the affected test
  (~2500 for the PROSACEuclidean one).
