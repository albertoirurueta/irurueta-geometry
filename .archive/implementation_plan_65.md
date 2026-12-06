# Implementation Plan

## Task summary

Issue #65 (bug): `PinholeCameraIntrinsicParameters.isValidMatrix(Matrix, double)` accepts upper-triangular 3x3 matrices
whose lower-right element is not 1 (e.g. `0.5`, `0`, `-1`). The check does `Math.abs(m(2,2)) - 1.0 <= threshold`, so
any `|m(2,2)| <= 1 + threshold` passes. The fix is `Math.abs(m.getElementAt(2, 2) - 1.0) <= threshold`, with tests for
`m(2,2)` = `0.5`, `0` and `-1`, all expected invalid.

This is a behaviour change: non-normalized matrices accepted before are now rejected by `isValidMatrix(Matrix)`,
`isValidMatrix(Matrix, double)` and anything calling them directly. `setInternalMatrix` normalizes before validating,
so it is not affected in practice. Public API signatures are unchanged and the Javadoc already says (3,3) must be 1.0.

Choices made on the user's behalf: apply exactly the fix proposed in the ticket; no Javadoc or Antora docs change
(no docs page describes this validation; `CHANGELOG.md` is updated by the release flow). A `-1` element is rejected
(no sign tolerance), as the ticket demands.

Source: GitHub issue #65
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Fix: `Utils.isUpperTriangular(m, threshold) && Math.abs(m.getElementAt(2, 2) - 1.0) <= threshold`" | Task 1 |
| 2 | "Add tests in `PinholeCameraIntrinsicParametersTest` with `m(2,2) = 0.5`, `0` and `-1`, all expected to be invalid." | Task 2 |
| 3 | derived: matrices with (3,3) equal to 1 (within threshold) remain valid, and existing `isValidMatrix`/constructor/`setInternalMatrix` tests keep passing | Task 2.2, Task 3 |
| 4 | derived: quality gates (Checkstyle, PMD, CPD, SpotBugs) and coverage stay green | Task 3 |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI. Project type: java-library. Antora docs in `docs/`.
- `src/main/java/com/irurueta/geometry/PinholeCameraIntrinsicParameters.java`:
  - `isValidMatrix(Matrix, double)` (~l.537): throws `IllegalArgumentException` for negative threshold, returns false
    if not 3x3, then `return Utils.isUpperTriangular(m, threshold) && Math.abs(m.getElementAt(2, 2)) - 1.0 <= threshold;`
    (the bug, ~l.548). `isValidMatrix(Matrix)` delegates with `DEFAULT_VALID_THRESHOLD` (1e-12).
  - Only production caller: `setInternalMatrix(Matrix, double)` (~l.210), after `normalize(...)`.
- `src/test/java/com/irurueta/geometry/PinholeCameraIntrinsicParametersTest.java` (~l.394-459) has
  `isValidMatrix_*` tests; none covers `m(2,2)` in `(-1 - t, 1)`. Uses `INTRINSIC_ROWS`, `INTRINSIC_COLS`,
  `ABSOLUTE_ERROR`, `Matrix.identity`.
- Conventions (CLAUDE.md): `final var` locals, test names `method_whenCondition_expectedResult`, package-private
  `@Test` methods.

## Implementation steps

### Group 1 — Fix and tests (Parallelizable: no — the tests must be validated against the fixed code in the same file set)

- [x] Task 1. Fix the `(3,3)` element check in `isValidMatrix(Matrix, double)` _(java)_ — fixed; group validated (mvn clean install green incl. Checkstyle/PMD/CPD/SpotBugs).
  - [x] Task 1.1. In `PinholeCameraIntrinsicParameters.java` replace
    `Math.abs(m.getElementAt(2, 2)) - 1.0 <= threshold` with `Math.abs(m.getElementAt(2, 2) - 1.0) <= threshold`.
  - [x] Task 1.2. Update the inline comment if needed so it states the element must be within `threshold` of 1.0.
- [x] Task 2. Add tests in `PinholeCameraIntrinsicParametersTest` _(java)_ — 4 new test cases; PinholeCameraIntrinsicParameters 96% line, 81% branch.
  - [x] Task 2.1. Add `isValidMatrix_whenLowerRightElementIsNotOne_returnsFalse` as a `@ParameterizedTest` with
    `@ValueSource(doubles = {0.5, 0.0, -1.0})` (or three separately named tests, no numeric suffixes): start from
    `Matrix.identity(3, 3)`, set `(2,2)` to the value, assert `isValidMatrix(m)` and
    `isValidMatrix(m, ABSOLUTE_ERROR)` are both false.
  - [x] Task 2.2. Add `isValidMatrix_whenLowerRightElementWithinThreshold_returnsTrue` (identity with `(2,2) = 1 ± 1e-6`,
    threshold `1e-5` is true, threshold `1e-7` is false) to pin both sides of the tolerance.
  - [x] Task 2.3. Confirm the new `0.5`/`0`/`-1` tests fail without the fix (reproduce-first) and pass with it.

### Group 2 — Validation (Parallelizable: yes — single task)

- [x] Task 3. Run tests and quality gates
  - [x] Task 3.1. Delegate to `iru-gate-runner`: run `PinholeCameraIntrinsicParametersTest`, then the full unit suite.
  - [x] Task 3.2. Delegate to `iru-gate-runner`: run `mvn verify` quality gates (Checkstyle, PMD, CPD, SpotBugs) and
    coverage; then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` if regenerated.
