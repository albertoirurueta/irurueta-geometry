# Implementation Plan

## Task summary

Add to `Triangle2D` the ability to compute its circumscribed circle (circumcircle: passes through the three
vertices) and its inscribed circle (incircle: tangent to the three sides), both returned as `Circle`. This was
previously a TODO comment at the end of `Triangle2D.java`, removed in PR #38 (issue #37).

Choices made on the user's behalf (the issue does not specify them; follow the existing `Triangle2D` conventions):
- API mirrors the `center`/`perimeter` families: instance `getXxx()` returning a new `Circle`, instance `xxx(Circle result)`
  writing into an existing one, and static variants taking a `Triangle2D` or three `Point2D` vertices.
  Names: `circumscribedCircle`/`getCircumscribedCircle` and `inscribedCircle`/`getInscribedCircle`.
- Degenerate (colinear/coincident) vertices throw the existing checked `ColinearPointsException` (same as
  `Circle(Point2D, Point2D, Point2D)`); a threshold overload uses `areVerticesColinear(threshold)` semantics
  (`DEFAULT_THRESHOLD` by default, `IllegalArgumentException` if negative).
- Computation is closed form over inhomogeneous coordinates (`getInhomX/Y`) so that the triangle's vertices are NOT
  mutated (`Circle.setParametersFromPoints` calls `normalize()` on its inputs).
- Public API is only extended, nothing existing changes. No `volatile`/synchronization (see `CLAUDE.md`).

Source: GitHub issue #39
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Add methods to `Triangle2D` that compute the circle passing through the three vertices (circumcircle)" | Task 1, Task 3 |
| 2 | "...and the circle tangent to the three sides (incircle)" | Task 2, Task 3 |
| 3 | derived: degenerate triangles raise `ColinearPointsException`, vertices are left unmodified | Task 1, Task 2, Task 3 |
| 4 | derived: results verified (circumcircle contains all vertices in its locus; incircle is at equal distance `r` from each side line; known triangles) and coverage stays >= 80% | Task 3 |
| 5 | derived: docs/changelog no longer say the feature is missing, and the quality gates still pass | Task 4, Task 5 |

## Current code state

- `src/main/java/com/irurueta/geometry/Triangle2D.java` (955 lines): vertices `vertex1..3` (`Point2D`), helpers
  `getArea()`, `areVerticesColinear([threshold])`, `getPerimeter()`/`perimeter(...)`, `getCenter()`/`center(...)`
  (instance + static pairs, instance `xxx(result)` forms), constants `DEFAULT_THRESHOLD`, `MIN_THRESHOLD`.
  No reference to `Circle` yet; no TODO remains.
- `src/main/java/com/irurueta/geometry/Circle.java`: `Circle()`, `Circle(Point2D center, double radius)`,
  `setCenterAndRadius(center, radius)`, `Circle(p1,p2,p3) throws ColinearPointsException` (normalizes inputs).
- `ColinearPointsException` is in the same package (checked).
- Tests: `src/test/java/com/irurueta/geometry/Triangle2DTest.java` (JUnit), `CircleTest.java`.
- Docs: `docs/modules/ROOT/pages/triangles-polygons.adoc:43` states the circles are not implemented (stale after this
  change); `docs/modules/ROOT/pages/whats-new.adoc` and `CHANGELOG.md` (`[Unreleased]`) need entries.
- Stack: Java 21 library, Maven (no wrapper), Checkstyle/PMD/CPD/SpotBugs at `verify`.

## Implementation steps

### Group 1 (Parallelizable: no — both tasks edit `Triangle2D.java`, and Task 3's tests depend on both)

- [x] Task 1. Add circumscribed circle methods to `Triangle2D` _(java)_ — Triangle2D.java; tests in Triangle2DTest (84% line coverage of Triangle2D; Checkstyle/PMD/CPD/SpotBugs clean).
  - [x] Task 1.1. Static `circumscribedCircle(Point2D v1, Point2D v2, Point2D v3, Circle result, double threshold) throws ColinearPointsException`:
    with `a = v1`, translate to `b = v2 - v1`, `c = v3 - v1` (inhomogeneous), `d = 2 (bx*cy - by*cx)`; if
    `|d|/2` (twice-area/2, i.e. signed area) <= threshold throw `ColinearPointsException`; center =
    `a + ((cy*|b|^2 - by*|c|^2)/d, (bx*|c|^2 - cx*|b|^2)/d)`, radius = `hypot` of that offset; call
    `result.setCenterAndRadius(new InhomogeneousPoint2D(...), radius)`. Negative threshold -> `IllegalArgumentException`.
  - [x] Task 1.2. Overloads: `(v1,v2,v3,result)` using `DEFAULT_THRESHOLD`; `(Triangle2D, result[, threshold])`;
    `(v1,v2,v3)` / `(Triangle2D)` returning a new `Circle`; instance `circumscribedCircle(Circle result[, double threshold])`
    and `getCircumscribedCircle([double threshold])`. Full Javadoc (`@throws` for both exceptions).
- [x] Task 2. Add inscribed circle methods to `Triangle2D` _(java)_
  - [x] Task 2.1. Static `inscribedCircle(v1, v2, v3, result, threshold) throws ColinearPointsException`: side lengths
    `la = |v2v3|`, `lb = |v3v1|`, `lc = |v1v2|`, `p = la+lb+lc`; if area <= threshold throw `ColinearPointsException`;
    center = `(la*v1 + lb*v2 + lc*v3)/p`, radius = `2*area/p`; `result.setCenterAndRadius(...)`.
  - [x] Task 2.2. Same overload family as Task 1.2 (`inscribedCircle`, `getInscribedCircle`).

### Group 2 (Parallelizable: no — tests need the methods from Group 1)

- [x] Task 3. Add tests to `Triangle2DTest.java` _(java)_
  - [x] Task 3.1. Circumcircle: right triangle (center = hypotenuse midpoint, radius = half hypotenuse), equilateral,
    random non-degenerate triangles (all three vertices `isLocus` of the circle; matches `new Circle(v1,v2,v3)`),
    result-parameter and new-instance variants agree, static vs instance agree.
  - [x] Task 3.2. Incircle: 3-4-5 right triangle (radius 1, center (1,1) for legs on the axes), random triangles
    (distance from center to each side line equals radius, `radius = area/semiperimeter`, center inside the triangle).
  - [x] Task 3.3. Error paths: colinear and coincident vertices throw `ColinearPointsException` for both methods;
    negative threshold throws `IllegalArgumentException`; vertices are unchanged after the calls.
  - [x] Task 3.4. Run the touched tests via the `iru-gate-runner` agent (`Skill iru-java-test` with `Triangle2DTest`),
    then coverage via `iru-java-coverage` for `Triangle2D` (target >= 80%).

### Group 3 (Parallelizable: yes — docs/changelog only, independent files)

- [x] Task 4. Update documentation _(untagged)_
  - [ ] Task 4.1. In `docs/modules/ROOT/pages/triangles-polygons.adoc` replace the stale TODO sentence (line 43) with a
    short description of `getCircumscribedCircle`/`getInscribedCircle` (formulas, `ColinearPointsException`).
  - [ ] Task 4.2. Add an entry under `[Unreleased]` -> `### Added` in `CHANGELOG.md` referencing #39, and an
    unreleased note in `docs/modules/ROOT/pages/whats-new.adoc` in the file's existing style.
- [x] Task 5. Final verification _(java)_
  - [ ] Task 5.1. Delegate to `iru-gate-runner`: `mvn clean install` (full tests + Checkstyle, PMD, CPD, SpotBugs);
    fix any finding. Afterwards `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
