# Implementation Plan

## Task summary

A pinhole camera matrix is defined up to scale, so `P` and `-P` are the same camera, but `PinholeCamera.decompose()`
returns a rotation composed with a reflection (determinant -1) when `det(Mp) < 0`. Make it return a proper rotation
for either sign, keep the setters that rebuild `Mp` as `K·R` consistent with that, and remove the 72
`fixCameraSign()` workaround calls from the estimator tests.

Source: GitHub issue #101
Base branch: develop
Evidence: none

Approach chosen (no user decision needed; prototyped outside the repository, see "Current code state"):

- **Decomposition**: in `computeIntrinsicsAndRotation()`, negate the orthogonal factor when `det(Mp) < 0`. The
  matrix itself is not touched, so `decompose()` keeps its sign (R3). The test is `det(Mp) < 0.0` and **not**
  `getCameraSign() < 0`, because `getCameraSign()` returns -1.0 for a zero determinant and singular cameras must keep
  today's behaviour.
- **Setters**: they keep writing `+K·R` in the left block. Before doing so they negate the whole matrix when it is a
  negative multiple of `K·R`, so that the fourth column becomes consistent with the new block. The resulting left
  block is exactly the one written today, so `setIntrinsicAndExtrinsicParameters(K, R, o)` keeps giving `[K·R | o]`
  and `pointAt` keeps giving the same matrix as today.
- **The setters' sign test must include the determinant of the rotation and the signs of the cached focal lengths**,
  not only `det(Mp)`. `pointAt` builds its rotation from an SVD and caches an improper one (measured: 151 of 200
  calls), and focal lengths may be negative; in both cases `det(Mp) < 0` although `Mp = +K·R`. A test on `det(Mp)`
  alone would negate the center in `pointAt` + setter, which works today.
- **No new field** in `PinholeCamera`: the sign is recomputed from the matrix. It is `Serializable` without an
  explicit `serialVersionUID`, so a field would change its serialized form.
- Nothing is reimplemented: the determinant comes from `com.irurueta.algebra.Utils.det`. No gaps were found in the
  irurueta dependencies.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). The camera `P = new PinholeCamera(K, R, C)` [...] whose matrix is then multiplied by -2.5, decomposes to a rotation with determinant +1" | unit test in `PinholeCameraTest` | Task 1.1, Task 1.4 | text |
| 2 | "AC2 (R2). For the `K`, `R`, `C` of AC4, the cameras with matrices `P` and `-2.5·P` give, after `decompose()`, intrinsic parameters [...], rotation matrices and inhomogeneous camera centers that are equal within 1e-6" | unit test in `PinholeCameraTest` | Task 1.1, Task 1.4 | text |
| 3 | "AC3 (R3). [...] the matrices returned by `getInternalMatrix()` before and after `decompose()`, each divided by the norm of the first three entries of its last row, are equal element by element within 1e-9, and `isCameraSignFixed()` is false before and after" | unit test in `PinholeCameraTest` | Task 1.1, Task 1.4 | text |
| 4 | "AC4 (R4). A camera built with `new PinholeCamera(K, R, C)` from fixed values [...] decomposes to intrinsic parameters, rotation matrix and center equal to those values within 1e-9, and the existing tests of `PinholeCameraTest` pass without changing their expected values or tolerances" | unit test plus `mvn test -Dtest=PinholeCameraTest` | Task 1.4, Task 1.6 | text |
| 5 | "AC5 (R5). For the camera `-P` [...] each of these leaves `getCameraCenter()` (after `decompose()`) equal to `C` within 1e-6 and the inhomogeneous projection of the 3D point (75.0, 85.0, 95.0) equal to the one given by `P` within 1e-6" | unit tests in `PinholeCameraTest`, one per operation | Task 1.2, Task 1.3, Task 1.5 | text |
| 6 | "AC6 (R5). On the camera `-2.5·P` of AC1, `setIntrinsicAndExtrinsicParameters(K, R, o)` [...] gives a camera whose `getImageOfWorldOrigin()` is (10.0, 20.0) within 1e-6 and whose projection [...] equals, within 1e-6, the one given by a new `PinholeCamera` on which the same call is made" | unit test in `PinholeCameraTest` | Task 1.3, Task 1.5 | text |
| 7 | "AC7 (R6). No `fixCameraSign()` call remains in `src/test/java/com/irurueta/geometry/estimators`, and the rotation-suggestion tests still pass" | `grep` plus 5 consecutive runs of `mvn test -Dtest='*PinholeCamera*EstimatorTest#*otation*'` | Task 2 | text |
| 8 | "AC8 (R1). The quality gates still pass" | `mvn clean install` | Task 4 | text |
| 9 | "AC-DOC. Functional documentation: Antora module ROOT [...] `pinhole-camera.adoc` [...] and the figure `docs/modules/ROOT/images/rq-decomposition.svg`" | `/iru-update-docs`, then `npm run build` in `docs/` without warnings | Task 3 | none |

## Current code state

- `src/main/java/com/irurueta/geometry/PinholeCamera.java`
  - `computeIntrinsicsAndRotation()` (private, line 2088) normalizes the matrix (positive scale), RQ-decomposes the
    left 3x3 block `mMp`, makes the diagonal of `K` positive and wraps `mDiag2 = D⁻¹·Q` in
    `new MatrixRotation3D(mDiag2, Double.POSITIVE_INFINITY)`. Its determinant is `sign(det(Mp))`.
    `Rotation3D.isValidRotationMatrix` only checks `|det|`, so improper matrices are accepted everywhere.
  - `setCameraRotation` (727), `setIntrinsicParameters` (871) and `setIntrinsicParametersAndRotation` (970) write
    `K·R` in the left block and keep the fourth column. `rotate` (762) combines the cached rotation **in place** and
    then calls `setCameraRotation`. `pointAt` (783) calls `setCameraRotation` and then rewrites the fourth column.
    Both `setIntrinsicAndExtrinsicParameters` overloads (1010, 1028) call `setIntrinsicParametersAndRotation` and then
    rewrite the fourth column; the constructors use them.
  - `intrinsicParameters` and `cameraRotation` are always both cached or both `null`.
  - `setIntrinsicParametersAndRotation` does not declare `CameraException`; its signature cannot change.
- Internal callers of `decompose()` that benefit without changes: `PinholeCameraRefiner.cameraToParameters` (929) and
  `AbstractPnPPinholeCameraEstimator.reflectedSolution` (988). `PinholeCameraRefiner.parametersToCamera` (908) calls
  `setIntrinsicAndExtrinsicParameters` on every residual evaluation.
- Tests: `PinholeCameraTest` has random tests for every setter, all on positive cameras. Commit `f23ee41e` added 72
  `fixCameraSign()` calls (36 `estimatedCamera`, 36 `estimatedCameraNoSuggestion`) and 36 identical comment lines in
  16 classes of `src/test/java/com/irurueta/geometry/estimators`. That commit also changed tolerances and added
  retries: those changes stay.
- Prototype results, values of AC4, for `P`, `-P` and `-2.5·P`: `decompose()`, every setter of R5, the round trip,
  `pointAt` followed by a setter and `setIntrinsicAndExtrinsicParameters(K, R, o)` all gave the expected result
  (center error below 2e-11, determinant +1). It also corrected `decompose()` + `fixCameraSign()` +
  `setIntrinsicParameters(K)`, which negates the center today.
- The working tree already had an uncommitted change in `.secrets.baseline` (shifted line numbers) before this work:
  do not revert it.

Out of scope, found while planning: `pointAt` writes a matrix with `det(Mp) < 0` about three times out of four
because it does not check the orientation of the rotation it builds, so the resulting camera looks away from the point.
Its matrix is not changed here. Report it as a follow-up.

## Implementation steps

### Group 1 — Parallelizable: yes (single task)

- [x] Task 1. Make `PinholeCamera` decompose to a proper rotation and keep its setters consistent _(java)_ — PinholeCamera.java and PinholeCameraTest.java; 1466 PinholeCamera tests + full suite 6560 pass, PinholeCamera 93% line / 75% branch coverage, mvn clean install with 0 Checkstyle/PMD/CPD/SpotBugs violations.
  - [x] Task 1.1. In `computeIntrinsicsAndRotation()` of
    `src/main/java/com/irurueta/geometry/PinholeCamera.java`, after `mDiag2.multiply(q)`, negate the orthogonal factor
    when the determinant of `mMp` is negative:
    ```java
    // K has a positive diagonal, so the determinant of the orthogonal factor has the sign of det(Mp). Since the
    // camera is defined up to scale, the factor is negated when needed so that it is a proper rotation.
    // Cameras with a singular left 3x3 block (zero determinant) are left untouched
    if (Utils.det(mMp) < 0.0) {
        mDiag2.multiplyByScalar(-1.0);
    }
    ```
    Use the `Utils` already imported by the class (the one `getCameraSign` uses). Do not use `getCameraSign()`.
  - [x] Task 1.2. Add a private helper (at the end of the class, in the `private` band) that negates the matrix when its
    left block is a negative multiple of the `K·R` about to be written:
    ```java
    private void fixSignForRotation(final Matrix rotation) {
        try {
            final var mp = internalMatrix.getSubmatrix(0, 0,
                    PINHOLE_CAMERA_MATRIX_ROWS - 1, PINHOLE_CAMERA_MATRIX_ROWS - 1);
            var sign = Math.signum(Utils.det(mp)) * Math.signum(Utils.det(rotation));
            if (intrinsicParameters != null) {
                // determinant of K is the product of its focal lengths, which might be negative
                sign *= Math.signum(intrinsicParameters.getHorizontalFocalLength())
                        * Math.signum(intrinsicParameters.getVerticalFocalLength());
            }
            if (sign < 0.0) {
                internalMatrix.multiplyByScalar(-1.0);
            }
        } catch (final AlgebraException ignore) {
            // sign cannot be determined, hence matrix is left unmodified
        }
    }
    ```
    Document in its Javadoc why the rotation and the focal lengths take part (improper rotation cached by `pointAt`,
    negative focal lengths), and that `intrinsicParameters` must still hold the previous value when it is called.
  - [x] Task 1.3. Call the helper with the 3x3 matrix `r` in `setCameraRotation`, `setIntrinsicParameters` and
    `setIntrinsicParametersAndRotation`, after `r` is obtained and **before** `this.intrinsicParameters` is
    reassigned and the left block is written. `rotate`, `pointAt` and both `setIntrinsicAndExtrinsicParameters`
    overloads need no code change. Update the Javadoc: `decompose()` overloads, `getCameraRotation()` (proper
    rotation whatever the sign; matrix sign unchanged) and the three setters (a negative matrix may be negated, so the
    camera center is kept when intrinsics and rotation do not change). `fixCameraSign()` and `getCameraSign()` do not
    change, and no public or protected signature changes.
  - [x] Task 1.4. In `src/test/java/com/irurueta/geometry/PinholeCameraTest.java`, add fixed constants for AC4
    (focal lengths 120.0 and 125.0, skewness 0.0005, principal point (95.0, 96.0), Euler angles 10, 12 and 14 degrees,
    center (60.0, 70.0, 80.0), 3D point (75.0, 85.0, 95.0)), `private` helpers to build `P` and a scaled copy
    (`new PinholeCamera(matrix)` from a copy of the matrix), and decomposition tests:
    - `decompose_whenNegativeSign_returnsProperRotation` (AC1),
    - `decompose_whenOppositeSigns_returnsSameParameters` (AC2),
    - `decompose_whenNegativeSign_keepsMatrixSignAndSignFixedFlag` (AC3; copy the matrix before `decompose()`,
      because `getInternalMatrix()` returns the live instance; also assert that `getCameraSign()` is -1.0),
    - `decompose_whenPositiveSign_returnsOriginalParameters` (AC4, tolerance 1e-9, `getCameraSign()` is 1.0).
  - [x] Task 1.5. In the same class, add setter tests:
    - one per operation of AC5 on `-P`, e.g. `setIntrinsicParameters_whenNegativeSign_keepsCenterAndProjection`,
      `setCameraRotation_when…`, `rotate_whenNegativeSignAndIdentity…`,
      `setIntrinsicParametersAndRotation_whenNegativeSign…` and the same method `…whenNegativeSignAndDecomposed…` for
      the round trip,
    - `setIntrinsicAndExtrinsicParameters_whenNegativeSign_setsImageOfWorldOrigin` (AC6),
    - regression tests for the cases the issue does not list:
      `setIntrinsicParameters_whenPointAtWasCalled_keepsCenter` (use a point for which the cached rotation is improper
      and assert that precondition: (1.0, 2.0, 3.0) with the AC4 camera),
      `setIntrinsicParameters_whenNegativeFocalLength_keepsCenter` (tolerance 1e-6) and
      `setIntrinsicParameters_whenSignFixedAfterDecomposition_keepsCenter`.
  - [x] Task 1.6. Run `PinholeCameraTest` plus `*PinholeCamera*Test` through the `iru-gate-runner` agent
    (`iru-java-test`): 0 failures, and no existing expected value or tolerance changed.

### Group 2 — Parallelizable: yes (single task; depends on Group 1)

- [x] Task 2. Remove the `fixCameraSign()` workaround from the estimator tests _(java)_ — 16 estimator test classes, 108 lines deleted, 5 runs of 136 tests with 0 failures and 0 errors.
  - [x] Task 2.1. In the 16 classes of `src/test/java/com/irurueta/geometry/estimators` that contain it, delete the 72
    lines `estimatedCamera.fixCameraSign();` / `estimatedCameraNoSuggestion.fixCameraSign();` and the 36 comment lines
    `// fix camera sign, which is arbitrary, so that the decomposed rotation is correct`. Change nothing else: the
    tolerances and retries of commit `f23ee41e` stay. The diff must be 108 deleted lines and no added line.
  - [x] Task 2.2. Check that `grep -rn "fixCameraSign" src/test/java/com/irurueta/geometry/estimators` prints nothing
    (`PinholeCameraTest` keeps its own calls).
  - [x] Task 2.3. Run `mvn test -Dtest='*PinholeCamera*EstimatorTest#*otation*'` 5 consecutive times through the
    `iru-gate-runner` agent: 0 failures and 0 errors each time. Do not relax a test to make it pass: a failure here must
    be diagnosed.

### Group 3 — Parallelizable: yes (single task; depends on Group 1)

- [x] Task 3. Update the documentation with `/iru-update-docs` (Antora module ROOT, equations in MathJax, figures in SVG)
  - [x] Task 3.1. `docs/modules/ROOT/pages/pinhole-camera.adoc`:
    - section "Representation: a single 3x4 matrix", list after the `decompose()` excerpt: the orthogonal factor is
      also given determinant +1;
    - section "Decomposing `Mp`: RQ decomposition into K and R": the sentence "from the top-left 3&#215;3 block
      `Mp = K·R`" must say that the relation holds up to scale and sign;
    - section `rq-signs`: with stem:[\sigma=\operatorname{sign}(\det\mathbf{M})], write
      stem:[\mathbf{K}=\mathbf{K}'\mathbf{D}], stem:[\mathbf{R}=\sigma\,\mathbf{D}^{-1}\mathbf{R}'], hence
      stem:[\mathbf{K}\mathbf{R}=\sigma\,\mathbf{M}] and stem:[\det\mathbf{R}=+1]; update the code excerpt with the
      determinant test; replace the NOTE (no advice to call `fixCameraSign()` before `decompose()`; say that
      the matrix sign is not changed, that setters take it into account, and keep the remark on singular `Mp`); update
      the sentence "hence the sign discussion above";
    - section "Code examples": remove the `fixCameraSign()` call and its comment from "Decompose a camera", and fix the
      sentence that says the call is what makes `R` a proper rotation. Compile and run the example (scratchpad) to
      confirm the values in its comments, `det R = +1` included.
  - [x] Task 3.2. `docs/modules/ROOT/images/rq-decomposition.svg`: update the texts "M = K·R, det M ≠ 0"
    (`M = ±K·R, det M ≠ 0`), the step 4 formula (`R = σ·D⁻¹·R′, σ = sign(det M)`), "R·Rᵀ = I, det R = sign(det M)"
    (`det R = +1`) and "proper rotation only if det M > 0 (camera sign +1)" (proper rotation for either camera sign).
    Render it and check that no text overflows its box.
  - [x] Task 3.3. Add an entry to `## [Unreleased]` / `### Fixed` of `CHANGELOG.md` and to "Unreleased" in
    `docs/modules/ROOT/pages/whats-new.adoc` (#101), mentioning `decompose()` and the corrected setters.
  - [x] Task 3.4. Run `npm run build` in `docs/`: no warnings.

### Group 4 — Parallelizable: yes (single task; depends on all previous groups)

- [x] Task 4. Run the full build and quality gates
  - [x] Task 4.1. Run `mvn clean install` through the `iru-gate-runner` agent: `BUILD SUCCESS` (unit tests, Checkstyle,
    PMD, CPD and SpotBugs).
  - [x] Task 4.2. Restore the regenerated file with
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
