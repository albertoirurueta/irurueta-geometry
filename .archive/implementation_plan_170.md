# Implementation plan: distance between uncertain 3D points, with its variance (#170)

## Task summary

`Point3D.distanceTo` gives a distance but not its error. Goal: given 3D points and their covariances, return the distance
between two points, or the length of the path through an ordered list of points, together with its variance and standard
deviation, by first-order propagation. It is needed by albertoirurueta/irurueta-ar#91.

Source: GitHub issue #170
Base branch: develop
Evidence: text; target: pr

Decisions made by the user:
- **Coincident points (R5) throw `CoincidentPointsException`**, the existing checked exception. In a path, this applies to
  consecutive points only: a path can visit the same place twice, and can be closed.
- **Covariances that are not positive semi-definite** are not checked with a decomposition. If the resulting variance is
  negative beyond rounding error, `IllegalArgumentException` is thrown; within rounding error it becomes 0.

Choices made on the user's behalf (challenge them in review):
- **One new immutable class, `DistanceUncertainty3D`**, created with static factory methods and with getters for the result.
  `Point3D` does not change.
- **"Coincident" means that the computed distance is exactly 0.** No threshold: the class cannot know the scale of the
  points. The Javadoc says that the approximation is only good when the errors are small compared with the distances.
- **Symmetry is checked with a relative tolerance**, 1e-9 times the largest absolute element. The default of
  `Utils.isSymmetric` is an absolute 1e-12, which rejects valid large covariances and accepts anything in tiny ones.
- **Paths of 2 points are accepted**, since R4 only rejects fewer than 2, and give the same result as the pair.
- **Points with coordinates that are not finite** (e.g. at infinity) throw `IllegalArgumentException`.
- **`Matrix` products are used rather than `MultivariateNormalDist.propagate`** of irurueta-algebra. The latter needs a
  single joint matrix, so independent points would need a mostly empty 3N x 3N one, and it returns a distribution when only
  a scalar is needed.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). For random pairs of points and covariances, the returned variance agrees with the variance of the distance over 100000 samples drawn from the joint distribution, within 5 %, both with and without cross-covariance" | unit tests `DistanceUncertainty3DTest` (Task 1.6) | Task 1 | text |
| 2 | "AC2 (R3). The same check for a path through 5 points, with independent and with correlated points" | unit tests `DistanceUncertainty3DTest` (Task 1.6) | Task 1 | text |
| 3 | "AC3 (R4). Each kind of invalid input throws `IllegalArgumentException`" | unit tests `DistanceUncertainty3DTest` (Task 1.8) | Task 1 | text |
| 4 | "AC4 (R5). Two coincident points give the documented result" | unit tests `DistanceUncertainty3DTest` (Task 1.9): `CoincidentPointsException` | Task 1 | text |
| 5 | derived: the new API is documented in Javadoc, the Antora site and the changelog | Javadoc build with `-Dshow=private` (Task 1.10); `/iru-update-docs` and the Antora build (Task 2) | Task 1, Task 2 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/Point3D.java`**: `distanceTo` and `sqrDistanceTo` use the inhomogeneous
  coordinates (`getInhomX/Y/Z`), which are not finite for a homogeneous point at infinity.
- **`src/main/java/com/irurueta/geometry/Accuracy.java`, `Accuracy3D.java`**: turn one covariance into an ellipsoid.
  `setCovarianceMatrix` only checks the size and runs an SVD, so its validation is not reusable here.
- **`src/main/java/com/irurueta/geometry/CoincidentPointsException.java`**: checked, extends `GeometryException`, used by
  `Triangle3D`.
- **`irurueta-algebra` 1.8.0-SNAPSHOT** (checked in its sources):
  - `Utils.isSymmetric(Matrix, double)` takes an absolute threshold, returns false if the matrix is not square, and
    **returns true when elements are `NaN`**, so finiteness must be checked first.
  - `Matrix.multiplyAndReturnNew`, `Matrix.newFromArray`, `Matrix.setSubmatrix`; `WrongSizeException` is checked.
  - `com.irurueta.statistics.MultivariateGaussianRandomizer(Random, double[] mean, Matrix covariance)` and
    `next(double[])` draw correlated samples, for the tests.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, tests named `method_whenCondition_expectedResult`, private
  test helpers, Javadoc on every member, private ones included.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Code

Parallelizable: yes (single task)

- [x] **Task 1. Add `DistanceUncertainty3D`** _(java)_ — implemented in `DistanceUncertainty3D.java`, tests in `DistanceUncertainty3DTest.java` (30 tests; 98.2 % line and 100 % branch coverage, the 2 missed lines being an unreachable catch of `WrongSizeException`; full suite 10128 tests, 0 failures, 3 skipped; no new Checkstyle/PMD/CPD/SpotBugs issues; Javadoc with `-Dshow=private` passes; license headers compliant).
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/DistanceUncertainty3D.java`, a `public final class`
    implementing `Serializable`, with the license header, final fields `distance` and `variance`, a private constructor, and
    this public API (static factories before the getters):

    ```java
    public static DistanceUncertainty3D between(
            Point3D point1, Matrix covariance1, Point3D point2, Matrix covariance2) throws CoincidentPointsException
    public static DistanceUncertainty3D between(
            Point3D point1, Matrix covariance1, Point3D point2, Matrix covariance2, Matrix crossCovariance)
            throws CoincidentPointsException
    public static DistanceUncertainty3D alongPath(List<? extends Point3D> points, List<Matrix> covariances)
            throws CoincidentPointsException
    public static DistanceUncertainty3D alongPath(List<? extends Point3D> points, Matrix jointCovariance)
            throws CoincidentPointsException
    public double getDistance()
    public double getVariance()
    public double getStandardDeviation()    // sqrt(variance)
    ```
  - [x] Task 1.2. Gradient. With `d_i = |p_(i+1) - p_i|` and `u_i = (p_(i+1) - p_i) / d_i`, the length is `sum d_i` and its
    gradient with respect to point `i` is `u_(i-1) - u_i`, leaving out the term that does not exist at either end. Compute it
    in one private helper shared by the four factories, which also rejects coordinates that are not finite
    (`IllegalArgumentException`) and throws `CoincidentPointsException` when a `d_i` is 0.
  - [x] Task 1.3. Variance, with `g` the gradient:
    - pair: `g1' C1 g1 + g2' C2 g2 + 2 g1' C12 g2`, without the last term when there is no cross-covariance.
    - independent path: `sum g_i' C_i g_i`, without building the joint matrix.
    - correlated path: `g' C g`, with the 3N x 3N matrix in the order `x1, y1, z1, x2, y2, z2...`.

    Use `Matrix` products in a private helper for `a' M b`. If the variance is negative, return 0 when its magnitude is at
    most 1e-9 times the sum of the absolute values of the products `|a_i M_ij b_j|`, and throw `IllegalArgumentException`
    otherwise. The tolerance must scale with those products and not with the result: a common translation error of both
    points cancels out, so a variance of 0 is legitimate.
  - [x] Task 1.4. Validation, all with `IllegalArgumentException` and a message: covariance not 3 x 3 (or joint one not
    3N x 3N), elements not finite, not symmetric (relative tolerance 1e-9 as a private constant); cross-covariance not 3 x 3 or
    not finite (**it does not have to be symmetric**); fewer than 2 points; number of covariances different from the number
    of points. Validate arguments before checking for coincident points, so that the exception does not depend on the
    points. Inputs are not modified nor kept.
  - [x] Task 1.5. Javadoc. In the class: the formula, that it is a first-order approximation valid when the errors are small
    compared with the distances between consecutive points, what happens with coincident points and why (the distance has no
    gradient there), that covariances are not fully checked to be positive semi-definite, and that covariances refer to
    inhomogeneous coordinates. In each factory: the order of the coordinates, `crossCovariance` is `E[e1 e2']` (rows of point
    1, columns of point 2, the top right block of the joint matrix), and every exception.
  - [x] Task 1.6. Create `src/test/java/com/irurueta/geometry/DistanceUncertainty3DTest.java`. Monte Carlo tests with fixed
    seeds, several random configurations each, 100000 samples from `MultivariateGaussianRandomizer` and a relative tolerance of
    5 %: `between_whenPointsAreIndependent_...`, `between_whenCrossCovarianceIsGiven_...`,
    `alongPath_whenPointsAreIndependent_...` and `alongPath_whenPointsAreCorrelated_...` (5 points), all ending in
    `returnsVarianceOfSampledDistances`. Random covariances are `A A'` plus a multiple of the identity, scaled so that standard
    deviations are about 1 % of the distances or less. Correlated cases must have cross terms that change the variance by
    more than the 5 % tolerance: assert it, so that a test cannot pass while the cross terms are ignored.
  - [x] Task 1.7. Exact tests: a hand-computed pair along one axis; standard deviation is the square root of the variance;
    `between` with a non-symmetric cross-covariance equals `alongPath` with the equivalent joint matrix, and changes if the
    cross-covariance is transposed; a zero cross-covariance equals none; an independent path equals the one with a block
    diagonal joint matrix; a path of 2 points equals the pair; an error common to both points (`C1 = C2 = C12`) gives variance 0
    and not `NaN` or an exception; homogeneous and inhomogeneous points give the same result; a closed path works; inputs are
    not modified; serialization round trip (with `SerializationHelper`, as in other tests).
    Note: a pair's variance cannot change when its cross-covariance is transposed (`g2 = -g1`), so the test asserts that it
    is equal, and block order is checked with a transposed cross block in a 3-point path.
  - [x] Task 1.8. Invalid input tests (AC3), for every factory it applies to: wrong size, not square, `NaN`, infinite, not
    symmetric, 0 and 1 points, different number of covariances, wrong size of the joint matrix, cross-covariance of wrong size
    or not finite, point at infinity, and a cross-covariance that makes the variance clearly negative. Also check that a
    large covariance (about 1e8) with rounding asymmetry is accepted and that a tiny one (about 1e-14) that is clearly not
    symmetric is rejected.
  - [x] Task 1.9. Coincident points tests (AC4): both `between` overloads and both `alongPath` overloads throw
    `CoincidentPointsException` with equal points (consecutive ones in a path), also when one is homogeneous and the other
    inhomogeneous; a path with equal points that are not consecutive does not throw.
  - [x] Task 1.10. Run `DistanceUncertainty3DTest`, then the full unit suite, coverage of `DistanceUncertainty3D`, and the
    quality gates (Checkstyle, PMD, CPD, SpotBugs, Javadoc with `-Dshow=private`) through the `iru-gate-runner` agent, for
    example `Agent({description: "Run distance tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill:
    \"iru-java-test\", args: \"DistanceUncertainty3DTest\"}) and report a compact summary"})`.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 2. Document the new class** — `CHANGELOG.md`, `points-lines-planes.adoc`, `whats-new.adoc` and the `reference.adoc` citation table; example output checked by running it (no tests or coverage apply); Antora build without errors or warnings; `package-lock.json` untouched.
  - [x] Task 2.1. `CHANGELOG.md`, `[Unreleased]`, `Added`: `DistanceUncertainty3D`, its four factories, and the exceptions for
    coincident points and invalid covariances. Reference #170.
  - [x] Task 2.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/points-lines-planes.adoc` and
    `whats-new.adoc`: a new section "Distance between uncertain points" (anchor `#distance-uncertainty`) with the equations for
    a pair and a path, when the approximation is valid, coincident points and a short code example whose output has been
    checked by running it; add the class to "Key classes" and to the page keywords, and an Unreleased entry to
    `whats-new.adoc` referencing #170. If a book is cited for the propagation of covariances (e.g. Hartley and Zisserman,
    chapter 5), check section and page in the book first.
  - [x] Task 2.3. Build the site without errors or warnings. Do not commit changes to `docs/package-lock.json`.
