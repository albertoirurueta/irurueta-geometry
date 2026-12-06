# Implementation Plan

## Task summary

`PinholeCameraIntrinsicParameters.isValidMatrix(Matrix, double)` checks element by element whether the 3x3 intrinsic
matrix is upper triangular, because `irurueta-algebra` used to lack that check. `irurueta-algebra` 1.5.0 (already the
version declared in `pom.xml`, see commit `fbc00af4`) provides `Utils.isUpperTriangular(Matrix, double)` and
`Utils.isLowerTriangular(Matrix, double)`, so the hand-written loop and its "(GitHub issue #44)" comment are replaced by
the library call. Behaviour must not change.

Approach chosen (no user decision needed): delegate to `Utils.isUpperTriangular(m, threshold)`; keep the existing
explicit 3x3 size check and negative-threshold `IllegalArgumentException` (the library also rejects negative thresholds
and non-square matrices, but the 3x3 requirement is specific to this class). `isLowerTriangular` has no use in this
repository, so nothing else changes. Semantics were verified against the 1.5.0 sources: both iterate over the strictly
lower elements and return false when `abs(x) > threshold`.

Source: GitHub issue #44
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "use them here once available" (`isUpperTriangular` from the Algebra library replaces the element-by-element check) | Task 1.1 |
| 2 | derived: the removed TODO/issue-reference comment no longer remains in the code | Task 1.1 |
| 3 | derived: `isValidMatrix` behaviour is unchanged (valid, non-triangular, bad (3,3), threshold boundary, wrong size, negative threshold) | Task 1.2 |
| 4 | derived: build, tests and quality gates (Checkstyle, PMD, CPD, SpotBugs) pass | Task 2 |

## Current code state

- `src/main/java/com/irurueta/geometry/PinholeCameraIntrinsicParameters.java`, `isValidMatrix(Matrix m, double threshold)`
  (around lines 536-560): throws `IllegalArgumentException` for `threshold < 0`, returns false unless `m` is 3x3, then
  runs a nested loop over `u in 0..2`, `v in 0..u-1` returning false if `abs(m(u, v)) > threshold`, then returns
  `abs(m(2, 2)) - 1.0 <= threshold`. A comment states that the Algebra library has no triangular check yet.
- Imports there: `com.irurueta.algebra.Matrix` and `WrongSizeException`; `Utils` is not imported (the Javadoc already
  mentions `com.irurueta.algebra.Utils.inverse` as text only).
- `irurueta-algebra` 1.5.0 `Utils.isUpperTriangular(Matrix, double)`: throws `IllegalArgumentException` if
  `threshold < MIN_THRESHOLD (0.0)`, returns false for non-square matrices, loops over the strictly lower elements
  with `abs(x) > threshold`. Identical result to the current loop for 3x3.
- Test: `src/test/java/com/irurueta/geometry/PinholeCameraIntrinsicParametersTest.java`,
  `isValidMatrix_whenValidAndInvalidMatrices_returnsExpectedResult` (around line 395) covers non-triangular, bad (3,3) and
  valid matrices. It does not cover the threshold boundary, a wrong-size matrix or a negative threshold.
- Project type: java-library, Maven (no wrapper), Java 21. Conventions in `CLAUDE.md` apply: `final var` locals, test
  names `methodBeingTested_whenCondition_expectedResult`, package-private test methods, no `volatile`.

## Implementation steps

### Group 1 (Parallelizable: no — Task 1.2 verifies the change made by Task 1.1 and both touch the same class under test)

- [x] Task 1. Use the Algebra triangular check in `PinholeCameraIntrinsicParameters` _(java)_
  (done: ~99% line coverage of the class, full `mvn verify` incl. Checkstyle/PMD/CPD/SpotBugs clean; the triangular check is combined with the (3,3) check in one `return` because PMD SimplifyBooleanReturns rejected the separate `if`)
  - [x] Task 1.1. In `PinholeCameraIntrinsicParameters.java`, add `import com.irurueta.algebra.Utils;` and in
    `isValidMatrix(Matrix, double)` replace the nested loop and the "(GitHub issue #44)" comment with
    ```java
    // check that provided matrix is upper triangular
    if (!Utils.isUpperTriangular(m, threshold)) {
        return false;
    }
    ```
    keeping the 3x3 check before it and the `(3,3)` check after it. Update the Javadoc wording if it refers to an
    element-wise check (none expected).
  - [x] Task 1.2. In `PinholeCameraIntrinsicParametersTest.java`, add tests (package-private, after the existing
    `isValidMatrix_*` test, named per convention):
    - `isValidMatrix_whenElementBelowDiagonalWithinThreshold_returnsTrue` and
      `isValidMatrix_whenElementBelowDiagonalAboveThreshold_returnsFalse` (e.g. element `(2, 0) = 1e-6` with
      threshold `1e-5` vs `1e-7`).
    - `isValidMatrix_whenMatrixIsNot3x3_returnsFalse`.
    - `isValidMatrix_whenThresholdIsNegative_throwsIllegalArgumentException`.
    Keep the existing test untouched.

### Group 2 (Parallelizable: yes)

- [x] Task 2. Validate _(java)_
  - [x] Task 2.1. Delegate to `iru-gate-runner` to run `PinholeCameraIntrinsicParametersTest` and the tests of classes
    using `PinholeCameraIntrinsicParameters` (e.g. `PinholeCameraTest`, `*Estimator*` classes that call it).
  - [x] Task 2.2. Delegate to `iru-gate-runner` to run the quality gates (`mvn clean install` without
    `-Dquality.skip`: Checkstyle, PMD, CPD, SpotBugs) and confirm no violations. Afterwards run
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 2.3. Check whether `docs/` or `CHANGELOG.md` mention the element-wise check or need an "Unreleased" entry
    (e.g. "Use `Utils.isUpperTriangular` from irurueta-algebra 1.5.0"); update only if so.
