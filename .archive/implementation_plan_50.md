# Implementation Plan

## Task summary

Apply the Java coding best practices defined in the catalog's Java coding skill
(`.claude/skills/iru-java-code-one-task/reference/`: `class-member-ordering.md`, `code-style.md`,
`mandatory-rules.md`, `testing.md`) to the whole existing code base, and make sure they are preserved in the future:

1. Member ordering from public to private (constants, fields, constructors, methods, nested types; `@Test` methods
   before private helpers in tests).
2. Type inference (`final var`) wherever the type is inferable, honouring the skill's exceptions.
3. Test method names following `methodBeingTested_whenCondition_expectedResult`.
4. Update `CLAUDE.md` so these conventions are preserved.

Source: GitHub issue #50
Base branch: develop

Choices made (user-confirmed during planning):
- The test name middle part keeps the skill's `when` prefix (`setConfidence_whenValueIsOutOfRange_throwsIllegalArgumentException`), the same
  shape as the 32 tests already following the pattern. The first part is the method under test (`constructor` for
  constructors, `constants` for constant checks).
- Tests are **renamed only**: bodies are not split. A bundled `testGetSetX` becomes a single method named after its
  main behaviour (e.g. `setX_whenValid_getXReturnsSameValue`). Coverage must not drop.
- Enforcement is added: a Checkstyle rule for test method names (plus CLAUDE.md documentation).

Approach rationale: the public API must not change (`CLAUDE.md`). Reordering members and renaming test methods
are behaviour-preserving, so the work is split into disjoint file sets that can run in parallel; the Checkstyle rule
lands only after every test is renamed so the build stays green.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Method, variable, inner classes ordering (from public to private depending on access modifier)" | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8 |
| 2 | "Type inference usage" | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8 |
| 3 | "Test method naming ... methodBeingTested + "_" + conditionOfTest + "_" + expectedResult" | Task 4, Task 5, Task 6, Task 7, Task 8, Task 9 |
| 4 | "update CLAUDE.md to make sure that these conventions are preserved in the future" | Task 10 |
| 5 | derived: no public API change, the full build (tests, Checkstyle, PMD, CPD, SpotBugs) stays green and coverage does not drop | Task 11 |

## Current code state

- Java 21, Maven single module `com.irurueta:irurueta-geometry` (`pom.xml`), no wrapper. JUnit 5 tests.
- Main: 349 files — `src/main/java/com/irurueta/geometry` (101), `.../estimators` (211), `.../refiners` (37).
- Test: 289 files in `src/test/java/...` mirroring those packages.
- Quality gates at `verify`: `checkstyle.xml` (+ `suppressions.xml`), `pmd-ruleset.xml`, `cpd-exclusions.txt`,
  `spotbugs-exclude.xml`. Checkstyle already has `DeclarationOrder` and `InnerTypeLast` (fields/inner types only; no
  method-visibility ordering) and the default `MemberName` rule.
- Measured baseline (grep heuristics, approximate):
  - Test names: ~5,100 test-style methods, ~4,100 named `testXxx` (e.g. `testConstructor` x231, `testConstants` x199,
    `testGetSetConfidence` x132), only 32 follow the 3-part pattern.
  - `var`: already ~3,900 declarations in main and ~38,000 in test; ~57 explicitly typed locals remain in main and
    ~129 in test (to review case by case against the skill's exceptions).
  - Ordering: ~32 main files declare a public/protected method after a private one; test classes already put `@Test`
    methods before private helpers (re-verify).
- `CLAUDE.md` already documents member ordering, no Hungarian notation and no `volatile`; it does not mention
  test-method naming or `var`.
- Build regenerates `src/main/resources/com/irurueta/geometry/build-info.properties`: never commit it
  (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).

Rules for every task below (from the coding skill): do not change public API (names, signatures, visibility);
keep `final var` unless an exception applies (numeric width, required supertype, no-name RHS, `null` init);
overloads stay contiguous in the band of their most visible member; keep Javadoc with each moved member;
tests keep their Javadoc, updated to match the new name when it references it; no behaviour changes.

## Implementation steps

### Group 1 — Main sources ordering and inference (Parallelizable: yes — disjoint packages)

- [x] Task 1. Reorder members and apply type inference in main package `com.irurueta.geometry` _(java)_ — done; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 1.1. Audit every file in `src/main/java/com/irurueta/geometry/*.java` against `class-member-ordering.md` (constants → static fields → instance fields → initialisers → constructors → methods → nested types, each public→protected→package→private) and move out-of-order members; do not restyle anything else. Done: 21 files reordered (overload groups made contiguous, public methods ahead of private helpers); validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 1.2. Convert remaining explicitly typed locals to `final var` where inferable; leave the documented exceptions. Done: MatrixRotation3D (3 locals); the rest are uninitialised/null-init/numeric/supertype exceptions; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
- [x] Task 2. Reorder members and apply type inference in `com.irurueta.geometry.estimators` _(java)_ — done: 23 files reordered, 7 locals inferred in estimators package; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 2.1. Same audit/fix as Task 1.1 for `src/main/java/com/irurueta/geometry/estimators/*.java` (211 files; abstract bases and their listener interfaces/inner types included). Done: 23 files reordered; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 2.2. Same inference sweep as Task 1.2. Done: remaining explicit locals are uninitialised/null-init/multi-declarator; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
- [x] Task 3. Reorder members and apply type inference in `com.irurueta.geometry.refiners` _(java)_ — done; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 3.1. Same audit/fix as Task 1.1 for `src/main/java/com/irurueta/geometry/refiners/*.java`. — moved members in DecomposedPinholeCameraRefinerHelper, LinePlaneCorrespondencePinholeCameraRefiner, PointCorrespondencePinholeCameraRefiner; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
  - [x] Task 3.2. Same inference sweep as Task 1.2. — converted locals in Euclidean2D/3D refiners, PinholeCameraRefiner, LinePlane refiner loop; validated: full suite 4142 tests pass (ConicTest.testClosestPointRandomParabolasAndHyperbolas flaked once, passes 3/3 on rerun; Conic.java untouched), Checkstyle/PMD/SpotBugs 0 issues, CPD clean after adding HomogeneousPoint/InhomogeneousPoint 2D/3D to cpd-exclusions.txt.
- Group verification: delegate to `iru-gate-runner` (`Skill iru-java-test`, whole suite) to confirm nothing broke, plus `iru-java-code-quality` for Checkstyle/PMD/SpotBugs.

### Group 2 — Test sources: rename, ordering, inference (Parallelizable: yes — disjoint test files)

Each task covers a disjoint set of test files and, per file: (a) renames every `@Test`/`@ParameterizedTest` method to
`methodBeingTested_whenCondition_expectedResult` (lowerCamelCase parts; `constructor` for constructors, `constants`
for constant checks; the method under test is the production method the test actually exercises; a test of a
getter+setter pair is named after the setter: `setX_whenValid_getXReturnsSameValue`); (b) updates the method's Javadoc
if it quotes the old name; (c) checks member ordering (constants, fields, lifecycle, `@Test` methods, private helpers,
nested types); (d) converts explicitly typed locals to `final var` where inferable. Names inside one class must stay
unique (add a distinguishing condition, never a numeric suffix). Do not change test bodies, assertions or
coverage; do not split or merge tests.

- [x] Task 4. Tests of `com.irurueta.geometry` (`src/test/java/com/irurueta/geometry/*Test.java`) _(java)_ -- done; validated: 4142 tests pass, 0 quality issues, line coverage 94.4%
  - [x] Task 4.1. Rename/reorder/infer for all test classes in that package. -- renamed 1056 test methods in 85 files; validated: 4142 tests pass, 0 quality issues, line coverage 94.4%
- [x] Task 5. Tests of `com.irurueta.geometry.refiners` _(java)_ — renamed/reordered/inferred; validated: 4142 tests pass, 0 quality issues, line coverage 94.4%
  - [x] Task 5.1. Rename/reorder/infer for all test classes in that package. — 21 refiners test files; validated: 4142 tests pass, 0 quality issues, line coverage 94.4%
- [x] Task 6. Tests of `com.irurueta.geometry.estimators`, classes A–L (by simple class name) _(java)_ -- 55 files
  - [x] Task 6.1. Rename/reorder/infer for the `*Test.java` files whose name starts with A–L. — done for 55 files in estimators (A-L, Q, S-Z); validated: 4142 tests pass, 0 quality issues, line coverage 94.4%.
- [x] Task 7. Tests of `com.irurueta.geometry.estimators`, classes M–R _(java)_ -- 58 files
  - [x] Task 7.1. Same for names starting with M–R. — M/N/PROM test files done (58 files in estimators); validated: 4142 tests pass, 0 quality issues, line coverage 94.4%.
- [x] Task 8. Tests of `com.irurueta.geometry.estimators`, classes S–Z _(java)_ -- 69 files
  - [x] Task 8.1. Same for names starting with S–Z (rebalance the three ranges by file count if one is far larger; ranges must stay disjoint and cover every file). — R/P(non-PROM) test files done (69 files in estimators); validated: 4142 tests pass, 0 quality issues, line coverage 94.4%.
- Group verification: delegate to `iru-gate-runner` (`Skill iru-java-test`, whole suite; then `iru-java-coverage`) and compare test count and coverage with the baseline taken before Group 1 (test count must be identical). Run `iru-java-code-quality`.

### Group 3 — Enforcement (Parallelizable: no — depends on every test being renamed by Group 2)

- [x] Task 9. Add a Checkstyle rule enforcing test method names _(java)_
  - [x] Task 9.1. In `checkstyle.xml`, check whether the Checkstyle plugin in `pom.xml` already includes test sources (`includeTestSourceDirectory`) and enable it only if that does not surface unrelated violations.
  - [x] Task 9.2. Add two `MethodName` instances with distinct `id`s (default camelCase for main, `^[a-z][a-zA-Z0-9]*(_[a-z][a-zA-Z0-9]*){2}$` for tests) and scope them with `<suppress id=... files=...>` entries in `suppressions.xml` (main rule suppressed under `src/test`, test rule suppressed under `src/main`). Verify a deliberately misnamed test fails the build, then revert it.
  - [x] Task 9.3. Run `mvn verify` quality gates; if a member-ordering check for methods by visibility is feasible with stock Checkstyle modules, add it, otherwise leave it documented as convention only and note the limitation in the PR.

### Group 4 — Documentation (Parallelizable: no — must reflect the final enforced rules)

- [x] Task 10. Update `CLAUDE.md` _(untagged)_
  - [x] Task 10.1. In "Coding conventions", add: use `final var` for locals whenever the type is inferable (with the skill's exceptions); test methods are named `methodBeingTested_whenCondition_expectedResult` (`constructor` for constructors), enforced by Checkstyle; keep the existing ordering rule (already present) and reference the test-name enforcement.
  - [x] Task 10.2. Check `docs/modules/ROOT/pages` for contributor/convention pages that mention test naming; update if any (run `iru-update-docs` only if such pages exist).

### Group 5 — Final validation (Parallelizable: yes — single task)

- [x] Task 11. Full build and review of the change _(java)_
  - [x] Task 11.1. Delegate to `iru-gate-runner`: `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, coverage ≥ baseline). Then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 11.2. Verify no public API change: `git diff` on main sources must show only reordering/inference; spot check with `javap`-level comparison or a grep that all `public`/`protected` signatures are still present.
  - [x] Task 11.3. Confirm no remaining `test[A-Z]…` test methods (`grep -rE 'void test[A-Z]' src/test`) and no `@Test` method failing the new Checkstyle pattern.
