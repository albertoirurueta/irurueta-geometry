# Implementation plan: left Jacobian of a rotation vector (#154)

## Task summary

The bundle adjuster of `irurueta-ar` needs the left Jacobian of the exponential map of SO(3) to obtain the derivatives of
a rotation respect to a rotation vector increment. This library does not have it, so `irurueta-ar` keeps its own copy
(`RotationIncrement.leftJacobian`). Goal: add it to `Quaternion`, accurate for any angle, without creating objects and
checking sizes.

Source: GitHub issue #154
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **Name and place.** `public static void rotationVectorToLeftJacobian(double[] rotationVector, Matrix result)` in
  `Quaternion`, right after both `rotationVectorToMatrixRotation`. It follows the `rotationVectorTo...` names and the
  "input first, result last" order of its neighbours.
- **Closed form of the 9 elements.** `[d]x^2 = d d' - a^2 I`, so each element is written directly. `Utils.skewMatrix` and
  `Matrix.multiply` of irurueta-algebra would need temporary matrices, against R3.
- **`1 - cos a` is computed as `2 sin^2(a / 2)`**, which does not lose precision for small angles.
- **Taylor series with two terms below 1e-4 rad.** The first omitted terms are below 1e-18, and above that angle the
  rounding error of `(a - sin a) / a^3`, once multiplied by `[d]x^2`, is below 1e-15.
- **Out of scope:** the "Related observation" of the ticket (`rotationVectorToMatrixRotation` returns the identity for
  angles not greater than 1e-7 rad), which the ticket itself leaves for another issue.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). For random, tiny and null rotation vectors, the result equals a central difference of `exp(d + h) exp(d)'` within 1e-8." | unit test `QuaternionTest#rotationVectorToLeftJacobian_whenAnyAngle_equalsCentralDifference` | Task 1.1, Task 1.2 | text |
| 2 | "AC2 (R2). The result for a null vector is exactly the identity." | unit test `rotationVectorToLeftJacobian_whenNullVector_returnsExactIdentity` | Task 1.1, Task 1.2 | text |
| 3 | "AC3 (R4). Invalid sizes throw `IllegalArgumentException`." | unit test `rotationVectorToLeftJacobian_whenInvalidSizes_throwsIllegalArgumentException` | Task 1.1, Task 1.2 | text |
| 4 | derived (R3): repeated calls create no objects, and the input vector is not modified. | unit tests `rotationVectorToLeftJacobian_whenCalledRepeatedly_allocatesNoMemory`, `rotationVectorToLeftJacobian_whenValid_doesNotModifyRotationVector` | Task 1.1, Task 1.2 | text |
| 5 | derived (R2): the result is accurate to rounding on both sides of the series threshold. | unit test `rotationVectorToLeftJacobian_whenAnyAngle_satisfiesRotationIdentity` | Task 1.1, Task 1.2 | text |
| 6 | derived: the new method is described in the changelog and in the documentation site. | `/iru-update-docs` and the Antora build | Task 2 | none |

## Current code state

- **`src/main/java/com/irurueta/geometry/Quaternion.java`** (2657 lines): the static methods on rotation vectors are
  `rotationVectorToRotationAxisAndAngle` (1665, 1733), `rotationVectorToQuaternion` (1750, 1830) and
  `rotationVectorToMatrixRotation` (1861, 1880). They throw `IllegalArgumentException` for wrong sizes, using
  `AxisRotation3D.AXIS_PARAMS` and `N_ANGLES` (both 3). Private constants go after the public ones (line 69).
- **`rotationVectorToMatrixRotation` cannot be used as `exp` in the tests of tiny vectors**: it returns the identity for
  angles up to `AXIS_NORM_THRESHOLD` (1e-7). `AxisRotation3D(axis, theta).asInhomogeneousMatrix(m)` is correct for them.
- **Reference implementation**: `com.irurueta.ar.sfm.RotationIncrement.leftJacobian` of `irurueta-ar` (same author and
  license), with the same formulas and threshold, but without size checks.
- **Tests**: `src/test/java/com/irurueta/geometry/QuaternionTest.java`. The tests of `rotationVectorToMatrixRotation` are
  at line 1868. `allocationBean()`, `WARM_UP_CALLS` and `MEASURED_CALLS` already exist, see
  `slerp_whenCalledRepeatedly_allocatesNoMemory` (2656).
- **Docs**: `docs/modules/ROOT/pages/rotations.adoc`, section `#jacobians` (table of methods and "Rotation vectors"
  paragraph), `docs/modules/ROOT/pages/whats-new.adoc` (Unreleased) and `CHANGELOG.md` (`[Unreleased]`, `Added`).
- **Dependencies checked**: irurueta-algebra, -numerical, -statistics and -sorting have no Jacobian or exponential map of
  SO(3). Nothing to reuse and nothing to report.
- **Precedent**: `.archive/implementation_plan_151.md` (`Quaternion.slerp`).
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them by hand.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, package-private tests named
  `method_whenCondition_expectedResult`, private test helpers, no `volatile`.
- Do not change existing public signatures or existing tests.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Left Jacobian

Parallelizable: yes (single task)

- [x] **Task 1. Add `Quaternion.rotationVectorToLeftJacobian`** _(java)_ — implemented in `Quaternion.java`, tests added in `QuaternionTest.java` (66 tests pass, full suite 9968/0 failures/3 skipped; new method 25/25 lines, 8/8 branches; no Checkstyle/PMD/CPD/SpotBugs issues; no doc comment warnings).
  - [x] Task 1.1. In `Quaternion.java`, add the private constant `LEFT_JACOBIAN_SERIES_THRESHOLD = 1e-4` (Javadoc
    explaining the choice) and, after the second `rotationVectorToMatrixRotation`, the public static method. Check sizes
    before writing anything. Read `x, y, z` into locals:

    ```java
    // J = I + first * [d]x + second * [d]x^2
    if (angle < LEFT_JACOBIAN_SERIES_THRESHOLD) {
        first = 0.5 - sqrAngle / 24.0;
        second = 1.0 / 6.0 - sqrAngle / 120.0;
    } else {
        final var halfSine = Math.sin(0.5 * angle);
        first = 2.0 * halfSine * halfSine / sqrAngle;
        second = (angle - Math.sin(angle)) / (sqrAngle * angle);
    }
    result.setElementAt(0, 0, 1.0 - second * (y * y + z * z));
    result.setElementAt(0, 1, second * x * y - first * z);
    // ... remaining elements
    ```

    Javadoc: definition `exp(d + h) = exp(J(d) h) exp(d)` to first order in `h`, the closed formula, meaning of `d`, that
    the rotation is applied on the left, behaviour for small angles, that no objects are created, `@param` and `@throws`.
    A short comment says why `Utils.skewMatrix` is not used (it would need temporary matrices).
  - [x] Task 1.2. Add tests to `QuaternionTest`, after those of `rotationVectorToMatrixRotation`, with private helpers at
    the end of the class for `exp` (by means of `AxisRotation3D`, identity for a null vector):
    - AC1: many random directions with angles 0, 1e-12, 1e-9, 1e-7, 1e-5, 1e-4, 1e-2, 1, close to pi, pi, and random up to
      2 pi. Column `i` of the numerical Jacobian is the vector of the skew-symmetric part of
      `(exp(d + h e_i) exp(d)' - exp(d - h e_i) exp(d)') / (2 h)`, with `h = 1e-5`. Tolerance 1e-8.
    - AC2: exactly the identity (tolerance 0.0), with a `result` that had other values before.
    - AC3: vectors of length 2 and 4, and matrices of 2x3, 3x2 and 4x4; `result` is not modified.
    - Criterion 4: allocated bytes measured as in the slerp test, for angles on both sides of the threshold; input vector
      bit-for-bit unchanged.
    - Criterion 5: `J(d) = exp(d) J(-d)`, `J(-d) = J(d)'` and `J(d) d = d` within 1e-14 for the same angles, plus both
      sides of the threshold (`1e-4 (1 -+ 1e-9)`), where both results differ by less than 1e-12.
  - [x] Task 1.3. Verify through the `iru-gate-runner` agent: `QuaternionTest`, coverage of the new method (100% of lines and
    branches), Checkstyle, PMD, CPD and SpotBugs without new issues, and `mvn javadoc:javadoc -Dshow=private` without
    warnings.

### Group 2 — Documentation

Parallelizable: yes (single task)

- [x] **Task 2. Document the new method** — `CHANGELOG.md`, `rotations.adoc` (table row and "Left Jacobian" paragraph) and
  `whats-new.adoc` (Unreleased) updated; Antora build succeeds with no warnings or errors; `docs/package-lock.json`
  unchanged. Documentation only, so no tests or coverage.
  - [x] Task 2.1. `CHANGELOG.md`, `[Unreleased]`, `Added`: one entry for `Quaternion.rotationVectorToLeftJacobian` (#154).
  - [x] Task 2.2. Run `/iru-update-docs` (target: antora) for `docs/modules/ROOT/pages/rotations.adoc` (section
    `#jacobians`: a row in the table, and a short paragraph with the definition, the formula and the small angle
    behaviour) and `docs/modules/ROOT/pages/whats-new.adoc` (Unreleased), and build the site. Do not commit changes to
    `docs/package-lock.json`.
