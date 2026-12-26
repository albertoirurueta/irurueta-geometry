# Implementation Plan

## Task summary

`AffineTransformation2DTest.transform_whenLineAndPoints_returnsExpectedResult` fails for about 0.1% of its random inputs.
The test is right and the code is wrong: `Line2D.setParametersFromPairOfPoints` takes the line from the last column of V
of a `SingularValueDecomposer` with its default convergence tolerance (`EPS = 1e-12`), so the line can miss its own two
points by up to about 1.4e-12, more than `Line2D.DEFAULT_LOCUS_THRESHOLD` (1e-12). The transformation itself is accurate.

Goal: compute the null vector with a tight convergence tolerance, in `Line2D` and in the methods of `Line2D` and `Plane`
that have the same defect.

Choices made:

- **Scope (decided by the user)**: the four methods with the same defect: `Line2D.setParametersFromPairOfPoints`,
  `Line2D.intersection`, `Plane.setParametersFromThreePoints` and `Plane.intersection`. `Plane.areColinearPoints` uses the
  same helper so that it always agrees with `setParametersFromThreePoints`.
- **SVD with a tight tolerance, not a cross product.** With nearly coincident points (separation 1e-8) the cross product
  leaves a residual of 4.2e-7, and the SVD with a tight tolerance about 1e-15.
- **Tolerance `4 * Math.ulp(1.0)`, with a retry using `SingularValueDecomposer.EPS`** if it does not converge: same as
  `AbstractPnPPinholeCameraEstimator.decomposeCovariance`. It converged for all the matrices measured (3.6 million).
- **The rank threshold does not change.** `setEps` also scales the threshold used by `getRank()`, which would change which
  points are considered coincident or collinear. The helper computes the previous threshold explicitly.
- **Test tolerances do not change** (R2 of the issue).

Source: GitHub issue #159
Base branch: develop
Evidence: text; target: pr

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. The test passes 1,000,000 consecutive runs." | the real test method run 1,000,000 times from a scratch harness (not committed) | Task 4.2 | text |
| 2 | "AC2. A deterministic test reproduces the previously failing input." | unit tests with literal inputs in `AffineTransformation2DTest`, `Line2DTest` and `PlaneTest`, which fail without the fix | Task 2.3, Task 3.4, Task 4.1 | text |
| 3 | "R1. Find the random inputs that fail and decide whether the code or the test is wrong." | failing inputs recorded below and used as literals in the tests | Task 4.1 | text |
| 4 | "R2. Fix the cause. Do not loosen the tolerance unless the failing cases are shown to be ill-conditioned." | unit tests + review of the diff: no tolerance is changed | Task 1, Task 2, Task 3 | text |
| 5 | derived: coincident points, collinear points and parallel lines or planes are still detected as before | existing tests + `NullSpaceHelperTest` | Task 1.2, Task 6.1 | text |

## Current code state

- `src/main/java/com/irurueta/geometry/Line2D.java`
  - `setParametersFromPairOfPoints(Point2D, Point2D, boolean)` (line 392): 2x3 matrix, SVD, `getRank() < 2` throws
    `CoincidentPointsException` unless `noThrow`; with `noThrow` the line is set anyway. `AlgebraException` is ignored.
  - `intersection(Line2D, Point2D)` (line 724): same with the parameters of both lines, `NoIntersectionException`.
  - `isLocus` compares the residual of the normalized line and point with `DEFAULT_LOCUS_THRESHOLD = 1e-12`.
- `src/main/java/com/irurueta/geometry/Plane.java`: `setParametersFromThreePoints` (SVD at line 343), `areColinearPoints`
  (line 409) and `intersection` (line 813) do the same with 3x4 matrices and rank 3.
- `src/main/java/com/irurueta/geometry/TransformationMatrixHelper.java`: example of a package-private `final` helper class.
- `src/main/java/com/irurueta/geometry/estimators/AbstractPnPPinholeCameraEstimator.java:893`: `decomposeCovariance`, the
  tight tolerance with a fallback. It is in another package, so it cannot be shared without making it public.
- `irurueta-algebra` 1.8.0-SNAPSHOT, `SingularValueDecomposer`: `setEps`, `getRank(double threshold)`, and default threshold
  `0.5 * sqrt(rows + cols + 1) * s[0] * eps`.
- The sign of the null vector is arbitrary (already documented in `points-lines-planes.adoc`); it changes for some inputs.

Measured before the fix (seeded random inputs):

| Method | Residual of 1e-12 or more | Maximum residual | With the tight tolerance |
|---|---|---|---|
| `Line2D` from two points | 0.10% | 1.4e-12 | 0 cases, 2e-15 |
| `Line2D.intersection` | 0.10% | 1.4e-12 | 0 cases, 2e-15 |
| `Plane` from three points | 0.57% | 2.1e-12 | 0 cases, 2e-15 |
| `Plane.intersection` | 0.56% | 2.1e-12 | 0 cases, 2e-15 |

Failing inputs (`h` = homogeneous coordinates of both points):

- **A** (input line, residual 1.1e-12): `h = [49.50806516552194, 74.96462286665343, -73.52110809129535, 65.72597882983032,
  -78.28400469240606, 69.38860046914522]`, translation `[-28.040267519025264, -38.91437261983073]`, scaleX
  `1.625068433336025`, scaleY `3.618325301684433`, skewness `32.83732868122783`, angle `66.25169974033255` degrees.
- **B** (transformed line, residual 1.1e-12): `h = [-60.749353533676185, 25.388430717855726, 2.5220522615961443,
  -22.416613421178823, 44.71359697213552, -40.615174590374025]`, translation `[15.007134891566182, 18.186485456817707]`,
  scaleX `3.189428336622593`, scaleY `3.0072389555687282`, skewness `-7.523192229251194`, angle `40.317925345910396` degrees.
- **C** (transformed line, residual 3.8e-11): `h = [24.190955727443296, -61.42725016811718, 0.48380840964563276,
  -98.76314717111691, 78.76308385867918, 2.926435757008946]`, translation `[72.50881392844948, 78.3046772817741]`, scaleX
  `4.777525909222046`, scaleY `4.315540554411518`, skewness `33.943423173892796`, angle `59.52921603469508` degrees.
- **D** (two rows of 3, residual 1.25e-12): `[-70.94727598365513, 95.44508293227034, 72.25263791929243]`,
  `[8.981737674628064, -86.50508930865341, -33.88102749379031]`.
- **E** (three rows of 4, residual 1.8e-12): `[1.1735467392993257, -14.783502068869751, 89.08350332062477,
  -23.895201790605626]`, `[-51.44406720780572, -65.2788009605445, -91.09332164464658, 23.265212821652767]`,
  `[81.24355264044942, 77.25833247153696, -71.13248404836688, 69.63436316001506]`.

## Implementation steps

### Group 1 — Shared helper

Parallelizable: yes

- [x] **Task 1. Add the package-private `NullSpaceHelper`** _(java)_ — NullSpaceHelperTest (9 tests; 100% line and branch coverage), full suite passes, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/NullSpaceHelper.java` (`final`, private constructor, license
    header, Javadoc explaining why the default tolerance is not enough and why the rank threshold is computed here):
    ```java
    /** Stores in result the unit null vector of m (rows x (rows + 1)); returns false if m does not have full row rank. */
    static boolean nullVector(final Matrix m, final double[] result) throws AlgebraException

    /** Decomposes with a tight tolerance, and retries with SingularValueDecomposer.EPS if it does not converge. */
    static void decompose(final SingularValueDecomposer decomposer) throws AlgebraException
    ```
    `nullVector` always fills `result` with the last column of V, also when it returns `false` (`noThrow` needs it), and
    decides the rank with `getRank(0.5 * Math.sqrt(rows + cols + 1.0) * s[0] * SingularValueDecomposer.EPS)`.
  - [x] Task 1.2. Add `src/test/java/com/irurueta/geometry/NullSpaceHelperTest.java`: residual below 1e-14 for inputs D and
    E (rows normalized to unit norm) and for random matrices; `false` for proportional rows (2x3) and for a row that is a
    combination of the others (3x4), with `result` filled and of unit norm; `true` for rows 1e-8 apart; and the fallback of
    `decompose`, following the existing test of `decomposeCovariance` (`AbstractPnPPinholeCameraEstimator`).

### Group 2 — Use the helper

Parallelizable: yes (different classes and different test classes)

- [x] **Task 2. Use `NullSpaceHelper` in `Line2D`** _(java)_ — Line2DTest (3 new tests, failing without the fix; Line2D 97.0% line, 88.6% branch coverage), full build passes, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. `setParametersFromPairOfPoints(Point2D, Point2D, boolean)`: replace the SVD with `nullVector`; throw
    `CoincidentPointsException` when it returns `false` and `noThrow` is `false`. Same signature and exceptions.
  - [x] Task 2.2. `intersection(Line2D, Point2D)`: same, throwing `NoIntersectionException` when it returns `false`. Remove
    the imports that are no longer used.
  - [x] Task 2.3. `Line2DTest`: deterministic tests with literals: the line through the two points of A and of D contains
    both points (`isLocus` with the default threshold), and the intersection of the two lines whose parameters are the rows
    of D belongs to both lines. Check that they fail without the change of `Line2D` (restore the change afterwards).
- [x] **Task 3. Use `NullSpaceHelper` in `Plane`** _(java)_ — PlaneTest (2 new tests, failing without the fix; Plane 96.1% line, 89.6% branch coverage), full build passes, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. `setParametersFromThreePoints`: use `nullVector`, throwing `ColinearPointsException` when it returns
    `false`; `normalized` is still `true`.
  - [x] Task 3.2. `areColinearPoints`: use `nullVector`. Move the construction of the 3x4 matrix of points, now duplicated
    in both methods, to a `private static` method.
  - [x] Task 3.3. `intersection(Plane, Plane, Point3D)`: use `nullVector`, throwing `NoIntersectionException` when it returns
    `false`. Remove the imports that are no longer used.
  - [x] Task 3.4. `PlaneTest`: deterministic tests with input E: the plane through the three points contains them, and the
    intersection of the three planes whose parameters are the rows of E belongs to them (residual of the normalized
    homogeneous vectors below 1e-12). Check that they fail without the change of `Plane` (restore the change afterwards).

### Group 3 — Issue test

Parallelizable: yes

- [x] **Task 4. Verify `AffineTransformation2DTest`** _(java)_ — full build passes (9939 tests, 0 failures, 3 skipped), no new Checkstyle/PMD/CPD/SpotBugs issues; test-only change, so no production coverage changes.
  - [x] Task 4.1. Move the checks of `transform_whenLineAndPoints_returnsExpectedResult` to a `private` helper that receives
    the points and the transformation, without changing any tolerance, and add
    `transform_whenPreviouslyFailingLineAndPoints_returnsExpectedResult`, which calls it with inputs A, B and C.
    Done: helper `assertTransformedLineAndPoints`. Without the `Line2D` fix the new test fails
    (`expected: <true> but was: <false>`), and each of A, B and C fails on its own; all pass with the fix.
  - [x] Task 4.2. AC1: run the real test method 1,000,000 times with 0 failures from a harness outside the repository
    (scratchpad), as 4 parallel processes of 250,000 runs. Record the result in this task. Do not commit the harness.
    Result: 1,000,000 runs, 0 failures (0 in each of the 4 processes, about 1.0 to 1.3 s each).
    With the previous `Line2D`: 1,075 failures in 1,000,000 runs (249, 265, 283, 278).

### Group 4 — Documentation and final checks

Parallelizable: no — Task 6 checks the result of Task 5 too

- [x] **Task 5. Update the documentation** — points-lines-planes.adoc (2D and plane "Numerical considerations"), CHANGELOG.md and whats-new.adoc; documentation only, no code or coverage change.
  - [x] Task 5.1. `docs/modules/ROOT/pages/points-lines-planes.adoc`: in "Numerical considerations" of the 2D join and meet,
    and in the plane join and meet, state the tolerance used, why the default one is not enough, and that the rank threshold
    is still the one of the default tolerance.
  - [x] Task 5.2. `CHANGELOG.md` (`[Unreleased]`, `### Fixed`) and `docs/modules/ROOT/pages/whats-new.adoc` (`Unreleased`):
    short entry for #159, noting that the sign of a line or plane built from points may differ from previous versions
    (it was already arbitrary).
- [x] **Task 6. Run the whole build** _(java)_ — `mvn clean install` and `mvn javadoc:javadoc -Dshow=private` succeed (9939 tests, 0 failures, 3 skipped; 0 Checkstyle/PMD/CPD/SpotBugs issues; 0 Javadoc warnings). Line/branch coverage: NullSpaceHelper 100%/100%, Line2D 97.0%/88.6%, Plane 96.1%/89.6%.
  - [x] Task 6.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc) and
    `mvn javadoc:javadoc -Dshow=private`, delegated to `iru-gate-runner`.
  - [x] Task 6.2. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`. Leave the user's
    uncommitted changes in `.secrets.baseline` and `docs/package-lock.json` as they are and out of any commit.

## Out of scope

- Other SVD null-space computations with the default tolerance (`Line3D`, `Conic`, `Quadric`, `PlanarProjection`, the
  transformations and the estimators): not measured here.
- `irurueta-algebra`: the default tolerance of `SingularValueDecomposer` (1e-12) limits the accuracy of its singular
  vectors. A tighter default there, with a rank threshold independent of `eps`, would make this helper unnecessary.
