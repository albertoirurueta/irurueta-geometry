# Implementation Plan

## Task summary

Add to `Conic` the ability to compute the intersection of a `Line2D` with the conic, which results in up to two points
(Irurueta PhD thesis, §1.2.6.1 "Line-conic intersections", Proof 1.2, eq. 1.34-1.44, printed pp. 8-9, PDF pp. 20-21;
already in the repository docs as `bib-phd-report`). This was previously a TODO comment at the end of
`src/main/java/com/irurueta/geometry/Conic.java` (removed from the code by #38, still present as the trailing
`// Not supported yet:` comment); implementing it removes that comment.

Choices made on the user's behalf (the issue does not specify them; follow existing `Conic`/`Line2D` conventions):
- API (all on `Conic`, mirroring the `getTangentLineAt`/`tangentLineAt` and `Line2D.getIntersection`/`intersection`
  families):
  - `Point2D[] getIntersections(Line2D line) throws NoIntersectionException` — a new array of 1 or 2 points.
  - `Point2D[] getIntersections(Line2D line, double threshold) throws NoIntersectionException`.
  - `int intersections(Line2D line, Point2D result1, Point2D result2, double threshold) throws NoIntersectionException`
    — writes into existing points and returns the number of intersection points (1 or 2; `result2` is left untouched
    when 1). Negative threshold -> `IllegalArgumentException`. Default threshold: `DEFAULT_LOCUS_THRESHOLD`.
- Outcomes: two distinct real points -> 2 points; tangent line (double root within the threshold, relative to the
  scale of the quadratic) -> 1 point; line misses the conic (complex roots) -> `NoIntersectionException` (same checked
  exception `Line2D.getIntersection` already uses, no new exception class); line contained in the conic (degenerate
  conic made of that line, so the intersection is the whole line, not up to two points) -> `NoIntersectionException`
  with an explanatory message.
- Method: homogeneous parametrisation of the line, so points at infinity (line parallel to a parabola axis or to a
  hyperbola asymptote) are handled without special cases. Take an orthonormal basis `p1, p2` of the null space of the
  line `l` (`l' p = 0`, via the 3x3 SVD of `l'`, as `Line2D.intersection` already does). Every point of the line is
  `p = s*p1 + t*p2`; the conic condition `p' C p = 0` becomes the homogeneous quadratic
  `s^2 S(p1,p1) + 2 s t S(p1,p2) + t^2 S(p2,p2) = 0` with `S(u,v) = u' C v`, which is the thesis' eq. 1.40-1.44 written
  in homogeneous form. Solve it with a numerically stable discriminant (`S12^2 - S11*S22`), handling `S11 ~ 0` (one
  root has `s = 0`/is the other basis point) and the all-zero case (line contained in the conic). Return the points as
  `HomogeneousPoint2D` (normalised by the default Point2D behaviour only when finite), so they can represent points at
  infinity.
- Neither the conic nor the line is mutated (work on copies/local matrices, no `normalize()` of the inputs), unlike
  `tangentLineAt`. Results are validated against `isLocus` of the conic and of the line.
- No `volatile`/synchronization (see `CLAUDE.md`); no Hungarian notation; public API only extended.
- **External validation and references:** validate against the thesis' derivation (eq. 1.34-1.44) and Hartley &
  Zisserman, *Multiple View Geometry in Computer Vision*, 2nd ed., ch. 2, p. 64 exercise 2.8(viii) (rank-2 dual conic
  `[l]x C [l]x` of the two intersection points; already cited in `reference.adoc`), plus an independent numeric
  reference (explicit substitution `y = m x + k` / `x = const` into the conic equation and solving the resulting
  quadratic). Cite every source actually consulted in the Javadoc (`@see`/reference paragraph) and in the Antora docs;
  do not cite one that was not consulted.

Source: GitHub issue #41
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Add a method to compute the intersection of a `Line2D` with a `Conic`" | Task 1, Task 2 |
| 2 | "which results in up to two points" | Task 1.2, Task 2.1, Task 2.2 |
| 3 | derived: lines missing the conic, tangent to it, contained in it, and invalid thresholds are handled with documented outcomes; inputs are not mutated | Task 1.2, Task 2.3 |
| 4 | derived: results verified for circle, ellipse, parabola and hyperbola (secant, tangent, external, through the center, parallel to an axis/asymptote giving a point at infinity, degenerate line pair); every returned point is locus of both line and conic; coverage stays >= 80% | Task 2 |
| 5 | derived: the algorithm is validated against external sources and an independent reference computation, and they are cited in Javadoc and Antora docs | Task 1.1, Task 2.4, Task 3.3 |
| 6 | derived: docs, changelog and the trailing TODO comment reflect the new feature; quality gates (Checkstyle, PMD, CPD, SpotBugs) still pass | Task 1.3, Task 3, Task 4 |

## Current code state

- `src/main/java/com/irurueta/geometry/Conic.java` extends `BaseConic` (fields `a..f`, matrix
  `[[a, b, d], [b, c, e], [d, e, f]]` via `asMatrix()`, `DEFAULT_LOCUS_THRESHOLD = 1e-12`, `MIN_THRESHOLD = 0`).
  Has `isLocus`, `getConicType`, `getTangentLineAt`/`tangentLineAt` (getter + `xxx(result, threshold)` pair;
  these normalise their inputs), and the closest-point family (#40; does not mutate inputs; uses private constants
  and a private `evaluate(...)` helper). The file ends with
  `// Not supported yet:` / `// - intersection of a Line2D with a conic ... (GitHub issue #41).`, which this work
  removes. Imports already include `Matrix`, `SingularValueDecomposer`, `AlgebraException`, `WrongSizeException`.
- `src/main/java/com/irurueta/geometry/Line2D.java`: `getIntersection`/`intersection` (two lines, throws
  `NoIntersectionException`), SVD null-space pattern at lines ~662-700 to copy. `NoIntersectionException` (checked,
  extends `GeometryException`, constructors `()`, `(String)`, `(String, Throwable)`, `(Throwable)`).
- Points: `Point2D.create()`, `HomogeneousPoint2D` (homogeneous coordinates; `isAtInfinity`/`getHomW` available).
- Tests: `src/test/java/com/irurueta/geometry/ConicTest.java` (JUnit 5).
- Docs: `docs/modules/ROOT/pages/conics-quadrics.adoc` (tangent lines section ~l.127-176 derives the same quadratic and
  says the TODO is "the internal TODO"; ~l.370-385 says the method "has not been written yet"; section "Distance from
  a point to a conic" at ~l.261 is the style precedent), `docs/modules/ROOT/pages/reference.adoc` (row ~l.143 says the
  thesis section "resolves the `Conic.java` issue #41 TODO"), `docs/modules/ROOT/pages/whats-new.adoc` and
  `CHANGELOG.md` (`[Unreleased] > Added`), `docs/modules/ROOT/images/` (SVG style: `conic-closest-point.svg`).
- Project type java-library (Maven, JUnit 5, JaCoCo; Checkstyle/PMD/CPD/SpotBugs at `verify`). Precedent plan:
  `.archive/implementation_plan_40.md`.

## Implementation steps

### Group 1 — implementation (Parallelizable: yes — single task)

- [x] Task 1. Implement the line-conic intersection in `Conic` _(java)_ — `Conic.java` only (3 public methods + 3 private helpers);
    no tests in this group (Group 2 owns them; existing ConicTest 25/25 pass); coverage of new code deferred to Task 2.5;
    Checkstyle/PMD/CPD/SpotBugs (`mvn verify -DskipTests`) clean. Basis of the line's null-space built analytically
    (cross products) instead of SVD: exact, no AlgebraException possible. Scratch note + numeric smoke checks in the scratchpad.
  - [x] Task 1.1. Re-read the thesis §1.2.6.1 (PDF pp. 20-21, `docs/modules/ROOT/attachments/irurueta-phd-thesis.pdf`)
    and Hartley & Zisserman exercise 2.8(viii); record what is taken from each (equations, worked values for tests)
    in a scratch note reused by Tasks 1.2, 2.4 and 3.3. Do not cite what was not consulted.
  - [x] Task 1.2. Add to `Conic.java`, with full Javadoc (equations, outcomes, exceptions, reference paragraph):
    ```java
    public Point2D[] getIntersections(Line2D line) throws NoIntersectionException
    public Point2D[] getIntersections(Line2D line, double threshold) throws NoIntersectionException
    public int intersections(Line2D line, Point2D result1, Point2D result2, double threshold)
            throws NoIntersectionException
    ```
    Implement the homogeneous quadratic described in the Task summary; throw `IllegalArgumentException` for a negative
    threshold and `NoIntersectionException` for a missing/contained line; do not mutate `line` or the conic; wrap
    `AlgebraException` into `NoIntersectionException` (keep catching unchecked exceptions per `CLAUDE.md` where a
    numerical failure could otherwise escape).
  - [x] Task 1.3. Remove the trailing `// Not supported yet:` comment block (the feature is now implemented).
  - [x] Task 1.4. Compile: `mvn -q -o compile -Dquality.skip=true`.

### Group 2 — tests (Parallelizable: yes — single task)

- [x] Task 2. Test the new `Conic` methods in `ConicTest.java` _(java)_ — 16 tests added to `ConicTest.java` only (41 tests, all pass; full suite 4040 pass; `mvn clean verify` Checkstyle/PMD/CPD/SpotBugs clean). Coverage with ConicTest alone: new code 100% lines, 31/32 branches (only the unreachable `NaN` scale guard missed); `Conic` overall 95.0% lines (476/501), 83.5% branches. Randomised tests use a fixed seed (`SEED`). Independent reference (explicit substitution of the line into the conic equation + quadratic formula) agreed with `getIntersections` on 1000 seeded random general conics/lines (>100 secants and >100 external lines checked; ill-conditioned near-tangent / near-parallel cases skipped).
  - [x] Task 2.1. Known cases: unit circle with a secant (two points), a tangent line (one point), an external line
    (`NoIntersectionException`), a line through the center; axis-aligned ellipse; parabola `y = x^2` with a secant and
    a vertical line (one finite point plus the point at infinity); hyperbola `xy = 1` with a line parallel to an
    asymptote (one finite point plus a point at infinity) and a line missing the branches; rotated/translated
    ellipse built with `setParametersFromPoints`.
  - [x] Task 2.2. Property tests with randomised conics and lines: every returned point is locus of the conic
    (`isLocus` with a relaxed threshold) and of the line; the number of points matches the sign of the discriminant;
    results are invariant to scaling the conic or the line by a nonzero factor; returned points agree with an
    independent reference (explicit substitution of the line into the conic equation and solving the quadratic).
  - [x] Task 2.3. Edge/error cases: negative threshold -> `IllegalArgumentException`; line contained in a degenerate
    conic (line pair) -> `NoIntersectionException`; line through the singular point of a line pair; neither the conic
    nor the line is mutated (compare parameters before/after); `intersections(...)` leaves `result2` untouched when
    there is one point and returns the count.
  - [x] Task 2.4. External validation: reproduce at least two worked examples from the consulted sources (thesis
    eq. 1.34-1.44 and/or Hartley & Zisserman 2.8(viii), e.g. checking `[l]x C [l]x` is the dual conic of the two
    returned points) with expected values, citing the source in a test comment; record the independent-reference
    comparison outcome for the PR description. (Done: thesis eq. 1.44 solved by hand for the circle, parabola and hyperbola cases; rank-2 dual conic property tested with the comment stating its source is the repo paraphrase in `reference.adoc`, H&Z not consulted directly.)
  - [x] Task 2.5. Run via `Agent({description: "Run ConicTest", subagent_type: "iru-gate-runner", prompt: "Invoke
    Skill({skill: \"iru-java-test\", args: \"ConicTest\"}) ..."})` and `iru-java-coverage` for `Conic`; the coverage of
    the new code must be >= 80%.

### Group 3 — documentation and quality gates (Parallelizable: no — validates the finished result)

- [x] Task 3. Update documentation and changelog — `CHANGELOG.md`, `whats-new.adoc`, `conics-quadrics.adoc` (new section `line-conic-intersection`, tangent paragraph and "Not supported yet" bullet updated, references bullet added), `reference.adoc` (thesis row and paragraph), new `images/conic-line-intersection.svg`; Antora build OK (no errors, 16 pages indexed by Pagefind, equations rendered as SVG, figure present).
  - [x] Task 3.1. `CHANGELOG.md` `[Unreleased] > Added`: entry for `Conic.getIntersections`/`intersections` (#41);
    `docs/modules/ROOT/pages/whats-new.adoc` `== Unreleased`: matching bullet.
  - [x] Task 3.2. `docs/modules/ROOT/pages/conics-quadrics.adoc`: add a section "Intersection of a line with a conic"
    (MathJax `stem:[...]`: the conic and line in matrix form, the homogeneous parametrisation `s p1 + t p2`, the
    resulting quadratic, discriminant cases secant/tangent/external, points at infinity, the line-contained case, API
    snippet); update the tangent-lines paragraph (~l.140) and the "Not supported yet" notes (~l.370-385) so they no
    longer say the method is unwritten (keep the `Quadric` unimplemented items); run `/iru-update-docs`.
  - [x] Task 3.3. `docs/modules/ROOT/pages/reference.adoc`: update the thesis row (~l.143) so it says the section is
    implemented by `Conic.getIntersections` instead of "resolves the TODO", and add any newly consulted source with the
    existing `bib-...` convention, cited with `xref:` from the new section.
  - [x] Task 3.4. Add an SVG figure under `docs/modules/ROOT/images/` (style of `conic-closest-point.svg`, legible in
    light and dark) showing a line meeting a conic in 0, 1 or 2 points; reference it with `image::` and alt text.
    Build the site with `/iru-build-docs` to check equations and images render.
- [x] Task 4. Run quality gates _(java)_ — Checkstyle/PMD/CPD/SpotBugs: 0 findings; `mvn clean install` (online) SUCCESS, 4040 tests, 0 failures; `build-info.properties` reverted. Note: an earlier offline run hit 2 unrelated flaky randomized pinhole-camera estimator tests (not reproduced).
  - [x] Task 4.1. Via `iru-gate-runner`: `iru-java-code-quality` (Checkstyle, PMD, CPD, SpotBugs) and
    `mvn clean install` equivalent with no new findings; then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` (never commit it).
