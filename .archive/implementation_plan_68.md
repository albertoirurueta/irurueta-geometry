# Implementation Plan

## Task summary

Fix the flaky unit test `PinholeCameraTest.project_whenDualQuadric_backProjectReturnsDualConic`
(`src/test/java/com/irurueta/geometry/PinholeCameraTest.java:2416`), which fails intermittently (~0.35% of runs) at
`assertTrue(dualConic2.isLocus(line1))` (line 2610).

Root cause: `Camera.backProject(DualConic, DualQuadric)` (`Camera.java:268`) back-projects the conic into the cone
`Q = Pᵀ·C·P` and then inverts it (`quadric.dualQuadric(result)`). The cone's apex is the camera centre (`Q·c = 0`), so
the matrix is rank-deficient by construction; `LUDecomposer` only reports an exact-zero pivot, so the inversion
"succeeds" with numerical noise. Round-tripping that result through `camera.project(dualQuadric)` and asserting
`dualConic2.isLocus(line_i)` at `DEFAULT_LOCUS_THRESHOLD = 1e-12` is down to chance. The retry loop only catches
`CameraException`, so an `AssertionFailedError` fails the test. Production code is not at fault; the defect is in the
test.

Chosen approach (test-only, same as the #34 fix, see `.archive/implementation_plan_34.md`):
- The back-projection test stops projecting the singular result and is renamed
  `backProject_whenDualConic_returnsDualQuadric`; it keeps the overload-agreement check.
- `Camera.project(DualQuadric)` / `PinholeCamera.project(DualQuadric, DualConic)` stay covered by a new test
  `project_whenDualQuadric_returnsDualConic` that uses a non-degenerate dual quadric (9 random planes) and checks a
  real geometric identity: `lᵀ·(P·Q*·Pᵀ)·l == (Pᵀ·l)ᵀ·Q*·(Pᵀ·l)`, i.e. `l` is a locus of the projected dual conic iff
  `Pᵀ·l` is a locus of the dual quadric.
- The optional production change from the ticket (`Q* = P⁺·C*·P⁺ᵀ`, no inversion) is out of scope and needs its own
  ticket; no production code changes here.

Source: GitHub issue #68
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Stop round-tripping through the singular inverse ... remove the `camera.project(dualQuadric)` / `project(dualQuadric, dualConic3)` block and the `dualConic2.isLocus(line_i)` assertions. Keep the checks that both `backProject(DualConic)` overloads agree, and rename the test" | Task 1 |
| 2 | "Keep `Camera.project(DualQuadric)` covered with a non-degenerate dual quadric ... both `project` overloads agree, plus a real geometric property" | Task 2 |
| 3 | "If a retry loop is still needed, make sure it can't end with an assertion on an ill-conditioned draw" | Task 1.3, Task 2.3, Task 3.2 |
| 4 | derived: neither test fails for any random draw (verified over hundreds of repeated runs) | Task 3 |
| 5 | derived: no production code changes; build, license header and quality gates stay green; changelog updated | Task 3, Task 4 |

## Current code state

- `src/test/java/com/irurueta/geometry/PinholeCameraTest.java`
  - `project_whenDualQuadric_backProjectReturnsDualConic` (line 2416): builds a `DualConic` from 5 random lines
    (retry while `rank(m2) < 5`), a random `PinholeCamera`; inside `try`: `camera.backProject(dualConic)` and the
    `backProject(dualConic, dualQuadric2)` overload (matrices compared), back-projects the 5 lines into planes and
    asserts they are locus of the dual quadric (meaningless: every plane goes through the camera centre), then
    `camera.project(dualQuadric)` / `project(dualQuadric, dualConic3)` and `dualConic2.isLocus(line_i)` (the flaky
    part). `catch (CameraException) { continue; }`, `numValid++; break;`, `assertTrue(numValid > 0)`.
    Declared `throws DecomposerException, WrongSizeException, CoincidentLinesException`.
  - `project_whenValidQuadric_returnsExpectedConic` (line 2801): the #34 analogue (non-degenerate quadric, checks
    `conic.getDualConic()` equals `camera.project(quadric.getDualQuadric())`); model for the new test.
  - Constants: `ABSOLUTE_ERROR = 1e-6`, `LARGE_ABSOLUTE_ERROR = 5e-5`, `VERY_LARGE_ABSOLUTE_ERROR = 1e-4`,
    `MIN_RANDOM_VALUE = -100`, `MAX_RANDOM_VALUE = 100`, `TIMES = 10`, `HOM_2D_COORDS`, `PINHOLE_CAMERA_ROWS/COLS`.
- `src/main/java/com/irurueta/geometry/Camera.java:268-278`: `backProject(DualConic, DualQuadric)` (unchanged).
- `src/main/java/com/irurueta/geometry/PinholeCamera.java:353`: `project(DualQuadric, DualConic)` computes
  `P·Q*·Pᵀ` after normalizing both inputs (unchanged).
- `src/main/java/com/irurueta/geometry/DualQuadric.java:91`: `DualQuadric(Plane × 9)` throws
  `CoincidentPlanesException`; `DualConic.isLocus(Line2D[, threshold])` at `DualConic.java:96`.
- `CHANGELOG.md` has an `## [Unreleased]` section (with `### Added`/`### Changed`; check whether `### Fixed` exists).
- Docs (`docs/modules/ROOT/pages/pinhole-camera.adoc:518-535`) already describe duality; no docs change.
- Stack: Java 21 library, Maven (no wrapper), JUnit 5; `CLAUDE.md` conventions apply (`final var`, test names
  `method_whenCondition_expectedResult`, package-private `@Test`, no Hungarian notation, `@Test` methods before
  `private` helpers).

## Implementation steps

### Group 1 — Fix the flaky test and keep `project(DualQuadric)` covered (Parallelizable: no — both tasks edit the same test class and Task 2 goes right after Task 1's test)

- [x] Task 1. Remove the singular-inverse round-trip from the back-projection test _(java)_ — renamed to `backProject_whenDualConic_returnsDualQuadric`; round trip and plane-locus assertions removed (also ill-conditioned); PinholeCameraTest, full `mvn clean install` green incl. Checkstyle/PMD/CPD/SpotBugs, no new issues.
  - [x] Task 1.1. In `PinholeCameraTest.java`, delete the "project dual quadric into dual conic" block
    (`camera.project(dualQuadric)`, `project(dualQuadric, dualConic3)`, the matrix equality and the five
    `dualConic2.isLocus(line_i)` assertions) from `project_whenDualQuadric_backProjectReturnsDualConic`.
  - [x] Task 1.2. Rename the test to `backProject_whenDualConic_returnsDualQuadric`; keep the equality check between
    `backProject(dualConic)` and `backProject(dualConic, dualQuadric2)`. Drop the plane-`isLocus` assertions only if
    they are kept for no reason other than the removed round trip; otherwise keep them as documented sanity checks
    (they pass because every back-projected plane goes through the camera centre). Drop now-unused imports/throws.
  - [x] Task 1.3. Keep the loop retrying only on `CameraException` (documented degeneracy of `backProject`), and make
    sure the only remaining assertions are well-conditioned (overload agreement is exact: same deterministic code).
- [x] Task 2. Add `project_whenDualQuadric_returnsDualConic` with a non-degenerate dual quadric _(java)_ — worst relative residual over 400 runs x 10 lines was 1.9e-16 (scaled by ||P||^2*||Q*||); tolerance `RELATIVE_ERROR = 1e-12`; temporary code removed; no new quality issues.
  - [x] Task 2.1. Add `@Test void project_whenDualQuadric_returnsDualConic()` right after Task 1's test, using the
    retry pattern (`numValid`, `for t < TIMES`, `catch (CoincidentPlanesException e) { continue; }`,
    `numValid++; break;`, `assertTrue(numValid > 0)`).
  - [x] Task 2.2. Per attempt: draw 9 random `Plane`s (random 4 coefficients in `MIN_RANDOM_VALUE..MAX_RANDOM_VALUE`
    via `UniformRandomizer`), build `new DualQuadric(p1..p9)`, create a random `PinholeCamera` from
    `Matrix.createWithUniformRandomValues(PINHOLE_CAMERA_ROWS, PINHOLE_CAMERA_COLS, ...)`.
  - [x] Task 2.3. Assertions: `camera.project(dualQuadric)` equals `camera.project(dualQuadric, dualConic3)`
    (`asMatrix()`); then for several random `Line2D`s `l`, with `plane = camera.backProject(l)` (that is `Pᵀ·l`),
    `lᵀ·C*·l` equals `planeᵀ·Q*·plane` using a relative tolerance (or `LARGE_ABSOLUTE_ERROR` on normalized
    values). Account for the normalization `project` applies to the inputs (compute both sides from the same
    normalized instances). If the identity proves ill-conditioned, restrict the check rather than widening the
    retry window blindly: an `AssertionError` from an ill-conditioned draw would itself be a new flake.
  - [x] Task 2.4. Measure the worst residual over a few hundred random runs (temporary loop/`@RepeatedTest`, as in
    #34) to choose the tolerance; remove the temporary code afterwards.

### Group 2 — Validate (Parallelizable: yes — single task)

- [x] Task 3. Prove the tests are stable and the build stays green _(java)_ (validated: all sub-tasks 3.1-3.4 done)
  - [x] Task 3.1. Delegate to `iru-gate-runner` (`Skill: iru-java-test`, selector
    `PinholeCameraTest#backProject_whenDualConic_returnsDualQuadric+project_whenDualQuadric_returnsDualConic`) so
    test output stays out of the main context. — both tests pass (selector run).
  - [x] Task 3.2. Stability check via `iru-gate-runner`: temporarily annotate both tests with `@RepeatedTest(500)`
    (or loop them); require 0 failures; revert the temporary annotation before finishing and confirm it is not in
    the diff. — @RepeatedTest(500) on both tests: 1000 runs, 0 failures; reverted, not in diff.
  - [x] Task 3.3. Run the full `PinholeCameraTest` class and the complete unit suite via `iru-gate-runner`; confirm
    nothing regressed and `PinholeCamera.project(DualQuadric, DualConic)` remains covered (`iru-java-coverage`).
    — full PinholeCameraTest and full unit suite pass (4202 tests; one unrelated flaky
    RANSACEuclideanTransformation2DRobustEstimatorTest failure on first run, clean on rerun, tracked in #70);
    project(DualQuadric, DualConic) fully covered (only the unreachable catch line is missed; PinholeCamera 93% lines).
  - [x] Task 3.4. Run `iru-check-license` on `PinholeCameraTest.java` and `iru-java-code-quality` (Checkstyle test
    rules: naming, visibility order) on the changed test file; fix findings in the changed code. Confirm
    `build-info.properties` is not part of the diff (`git checkout --` it if the build touched it). — license header
    present; mvn install: 0 Checkstyle violations, PMD/CPD/SpotBugs pass; build-info.properties restored, not in diff.

### Group 3 — Changelog (Parallelizable: yes — single task)

- [x] Task 4. Record the fix in `CHANGELOG.md` _(untagged)_
  - [x] Task 4.1. Under `## [Unreleased]` add (or reuse) `### Fixed` with one line: `PinholeCameraTest` no longer
    round-trips a back-projected (singular) dual quadric through `project`, which failed intermittently on the
    dual-conic locus assertions; `project(DualQuadric)` is now tested with a non-degenerate dual quadric (#68).
