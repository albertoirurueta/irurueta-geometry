# Implementation Plan

## Task summary

Add to `Quadric` the ability to compute the shortest distance from a 3D point to the quadric and the closest point of
the quadric to a given point. This was previously two TODO comments at the end of `Quadric.java`, replaced in PR #38
(issue #37) by the comment "Not supported yet: shortest distance of a point to a quadric and closest point to a quadric
(GitHub issue #42)". It is the 3D counterpart of issue #40 (`Conic`, already merged); follow that implementation and its
archived plan (`.archive/implementation_plan_40.md`). Note: issue #40 was resolved by merged PR #47 (there is no PR
#41; issue #41 is the unrelated line-conic intersection). Reuse its approach, structure, tests and docs style, including
the canonical-frame/scale-independence fix and the review fixes applied later in that PR.

Choices made on the user's behalf (the issue does not specify them; mirror the `Conic` conventions):
- API mirrors `Conic`: `getClosestPoint(Point3D)` returns a new `Point3D`, `closestPoint(Point3D point, Point3D result,
  double threshold)` writes into an existing one, `getShortestDistance(Point3D)` returns the non-negative Euclidean
  distance. Threshold overloads default to `DEFAULT_LOCUS_THRESHOLD` and throw `IllegalArgumentException` if negative.
- Method: Lagrange multipliers on inhomogeneous coordinates. With `A` the upper-left 3x3 block, `g` the 3-vector and `f`
  the scalar of the quadric `x'Ax + 2g'x + f = 0`, stationary points of `|x - p|^2` satisfy `(I + lambda*A) x = p -
  lambda*g`. Diagonalise `A = R diag(mu1, mu2, mu3) R'` (symmetric 3x3 eigen-decomposition), substitute into the
  constraint to obtain a polynomial in `lambda` of degree <= 6, solve for its real roots, recover candidate points, keep
  the nearest. Must handle ellipsoids, spheres, paraboloids, hyperboloids (one/two sheets), cones-free cases, cylinders
  and rotationally symmetric quadrics (repeated eigenvalues) uniformly.
- Hard cases: query point with zero components along principal axes (denominators `1 + lambda*mu_i` vanish, solutions
  with a free component, e.g. center of a sphere or a point on a principal axis of a spheroid): handle explicitly (return
  any closest point; the sphere center returns the point along +x from the center with distance `radius`).
- Computation is done in a canonical frame (translated to the quadric center / paraboloid vertex and scaled by a size
  measure) so results are independent of quadric size and position, as done for `Conic` in #40 (second commit of PR #47).
- Degenerate quadrics (singular 4x4 matrix: cones, planes pairs, cylinders if singular, points) and quadrics without
  real points (imaginary ellipsoid) have no well-defined result: throw a new checked `DegenerateQuadricException`
  (public API only extended). Detect with relative, scale-independent tests.
- No `volatile`/synchronization (see `CLAUDE.md`); no Hungarian notation; unchecked failures of numerical routines must not
  leak out as raw runtime exceptions (document behavior).
- If the closed-form-polynomial route proves unreliable for some class (e.g. near-repeated eigenvalues), fall back to a
  robust iterative refinement (Newton on the Lagrange system from the polynomial candidates); decide in Task 2.0 after
  checking against brute force. Record the decision in the Javadoc.
- External validation and references: validate against external sources, not only the repository's own tests, and cite
  every source actually consulted in the Javadoc and in the Antora `reference.adoc` (`bib-...` anchors). Candidates:
  D. Eberly, "Distance from a Point to an Ellipse, an Ellipsoid, or a Hyperellipsoid" (Geometric Tools); Hartley &
  Zisserman, "Multiple View Geometry in Computer Vision", 2nd ed. (quadric notation); Wikipedia "Quadric". Do not cite a
  source that was not consulted.
- Antora documentation: explain the concept with MathJax equations and new SVG figures under
  `docs/modules/ROOT/images/`, styled like `conic-closest-point.svg` / `quadrics.svg`.

Source: GitHub issue #42
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Add methods to `Quadric` to compute the shortest distance from a 3D point to the quadric" | Task 2, Task 3 |
| 2 | "...and the closest point on the quadric to a given point" | Task 2, Task 3 |
| 3 | "Previously tracked as TODO comments ... removed in PR #38": the pending-work comment is removed when implemented | Task 2.3 |
| 4 | derived: degenerate/imaginary quadrics and negative thresholds are rejected with documented exceptions; the input point is not mutated | Task 1, Task 2, Task 3 |
| 5 | derived: verified for sphere, ellipsoid, paraboloid, hyperboloids and cylinder, with points inside/outside/on the quadric, on principal axes and at the sphere center; closest point is locus and no sampled locus point is closer; coverage >= 80% | Task 3 |
| 6 | derived: expected values derived from Eberly's published formulas (independent bisection solver) and cross-checked against brute-force sampling; the consulted sources contain no numeric worked examples (user decision); sources cited in Javadoc and Antora | Task 2.0, Task 2.2, Task 3.5, Task 4.3 |
| 7 | derived: docs/changelog reflect the feature (equations + SVG figures) and quality gates pass | Task 4, Task 5 |

## Current code state

- `src/main/java/com/irurueta/geometry/Quadric.java` (706 lines) extends `BaseQuadric` (4x4 symmetric matrix `[[a,b,c,d],
  ...]`, `DEFAULT_LOCUS_THRESHOLD`, `MIN_THRESHOLD`). Has `isLocus`, `getTangentPlaneAt`/`tangentPlaneAt` (throw
  `NotLocusException`), `getDualQuadric`, `intersectWith(Plane)`. The pending-work comment is at line 705.
- Precedent: `Conic.getClosestPoint`/`closestPoint`/`getShortestDistance` + `DegenerateConicException` (PR #47); roots via
  `irurueta-numerical` `LaguerrePolynomialRootsEstimator`; `irurueta-algebra` provides `Matrix` and decomposers (check for
  a symmetric eigen-decomposition; `SingularValueDecomposer` is already imported by `Quadric`).
- Tests: `src/test/java/com/irurueta/geometry/QuadricTest.java`; exception tests mirror `DegenerateConicExceptionTest`.
- Docs: `docs/modules/ROOT/pages/conics-quadrics.adoc` (Quadrics section, line ~60+), `reference.adoc`, `whats-new.adoc`,
  `CHANGELOG.md` `[Unreleased] > Added`.
- Project type java-library (Maven, JUnit 5, JaCoCo, Java 21). Precedent plans: `.archive/implementation_plan_40.md`.

## Implementation steps

### Group 1 — exception and algorithm (Parallelizable: no — Task 2 uses the exception from Task 1)

- [x] Task 1. Add `DegenerateQuadricException` _(java)_ — implemented; tests in DegenerateQuadricExceptionTest (4 tests, 100% line coverage), license header and Javadoc compliant, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/DegenerateQuadricException.java`: checked exception extending
    `GeometryException`, copying `DegenerateConicException` (constructors `()`, `(String)`, `(String, Throwable)`,
    `(Throwable)`, license header, Javadoc).
  - [x] Task 1.2. Add `DegenerateQuadricExceptionTest.java` mirroring `DegenerateConicExceptionTest`. — added `src/test/java/com/irurueta/geometry/DegenerateQuadricExceptionTest.java`; validated with the group.
- [x] Task 2. Implement closest point / shortest distance in `Quadric` _(java)_ — rework (Tasks 2.5-2.7) implemented in Quadric.java and QuadricTest.java (4 regression tests, CLOSEST_POINT_TIMES 28 -> 100); group-validated: QuadricTest + DegenerateQuadricExceptionTest 43/43 green, full suite 4071 green, Quadric 96.2% line / 91.1% branch coverage (DegenerateQuadricException 100%), no new Checkstyle/PMD/CPD/SpotBugs issues, Javadoc build passes, license headers compliant. 200-seed stress (60000 cases): 0 DegenerateQuadricException on valid quadrics, max closest-point error 6.4e-14 vs Eberly bisection. First pass: implemented in Quadric.java (+ Javadoc tweak in DegenerateQuadricException.java: cylinders are supported), 7 core tests added to QuadricTest.java (Quadric 88.7% line / 77.5% branch coverage; the Jacobi rotation body and Laguerre retry fallbacks are not yet exercised, left for Task 3 rotated/randomized tests); Javadoc build passes; full suite (4053 tests) green; no new Checkstyle/PMD/CPD/SpotBugs issues. Validated ad hoc against an independent brute-force reference (ray casting from the query point + local refinement) on 12000 random rotated/translated/scaled quadrics with the final code (12 classes, 6000 with exact and 6000 with near hard cases): 0 failures, algorithm never worse than brute force by more than 6.1e-11 relative (7.7e-9 on near-hard-case/near-sphere stress inputs). Sources consulted: Eberly (Geometric Tools PDF, section 3), Wikipedia 'Quadric'; Hartley & Zisserman NOT consulted (not cited).
  - [x] Task 2.0. Research and read the external sources listed in the summary; record what was taken from each
    (equations, worked examples, test values). Decide between pure polynomial route and polynomial + Newton polishing
    after a quick brute-force check.
  - [x] Task 2.1. Check `irurueta-algebra` for a symmetric eigen-decomposition (else use SVD of the symmetric block or a
    private Jacobi routine) and `irurueta-numerical` for a root estimator usable for degree 6 (Laguerre).
  - [x] Task 2.2. Add to `Quadric.java`:
    ```java
    public Point3D getClosestPoint(Point3D point) throws DegenerateQuadricException
    public Point3D getClosestPoint(Point3D point, double threshold) throws DegenerateQuadricException
    public void closestPoint(Point3D point, Point3D result, double threshold) throws DegenerateQuadricException
    public double getShortestDistance(Point3D point) throws DegenerateQuadricException
    public double getShortestDistance(Point3D point, double threshold) throws DegenerateQuadricException
    ```
    Full Javadoc with the equations and a reference paragraph citing consulted sources (author, title, year, URL/DOI).
    Do not mutate the input point (use inhomogeneous coordinates, not `normalize()`).
  - [x] Task 2.3. Remove the "Not supported yet ... (GitHub issue #42)" comment at the end of `Quadric.java`.
  - [x] Task 2.4. Compile (`mvn -q -o compile -Dquality.skip=true`).
  - [x] Task 2.5. Fix `refineStationaryPoint` in `Quadric.java`: return `false` (candidate rejected) when Newton
    exhausts its iterations without converging, so a spurious hard-case candidate can never win. Re-check that no valid
    case loses its only candidate (brute-force comparison, as in Task 2's first pass). — Done: returns false after the loop. Brute-force re-check (200 seeds x 100 random quadrics, 90x180 ray grid + pattern search): algorithm never worse than brute force by more than 2.4e-14 relative, no valid case lost its candidate. The re-check also exposed a pre-existing miss (negated paraboloid, seed 1089 iteration 96: unpolished Laguerre roots had imaginary parts ~1e-5, so 2 real roots were dropped and distance was 9.08 instead of 1.96), fixed by enabling Laguerre root polishing.
  - [x] Task 2.6. Add a robust fallback root finder used when `LaguerrePolynomialRootsEstimator` fails on all retries
    (e.g. companion-matrix eigenvalues via `irurueta-algebra`, or real-root isolation by bracketing/bisection on the
    degree-6 polynomial, which also suffices since only real roots are needed). Valid quadrics must never surface as
    `DegenerateQuadricException` because of a root-finder failure; keep catching `RuntimeException` per `CLAUDE.md`. — Done: `estimateComplexRootsWithRetries` (Laguerre, reversed, shifted; each catching `NumericalException | RuntimeException`) falls back to `isolateRealRoots` (recursive derivative-based isolation within the Cauchy bound + bisection, touching roots at critical points); `closestPoint` still wraps `RuntimeException` into `DegenerateQuadricException`; `NumericalException` no longer propagates from the private chain.
  - [x] Task 2.7. Add regression tests in `QuadricTest.java` for the failing inputs: query
    (4.7832020371237265, 0.9386206677450566, 0.435154336909712) on the ellipsoid with semi-axes (3, 2, 1) (closest point
    must be stationary, error <= 1e-9), and the two-sheet hyperboloid cases from the resize test (seed 42 iteration 62
    size 1e3; seed 123456 iteration 22 size 1) reproduced as fixed inputs; widen the randomized resize/property tests'
    iteration count enough to exercise them deterministically. Re-run the 200-seed stress check ad hoc and record the result. — Done: 4 regression tests (Eberly point, large and unit two-sheet hyperboloids hitting the fallback, negated paraboloid), all failing on the previous code; `CLOSEST_POINT_TIMES` 28 -> 100. Ad hoc 200-seed stress (scratch harness, not committed; Eberly + property + resize generators, 200 seeds x 100 iterations = 60000 cases, 108 Laguerre fallbacks): 0 DegenerateQuadricException on valid quadrics; Eberly closest-point error max 6.4e-14, distance error max 2.0e-15; resize relative error max 2.9e-14; far-translation (1e4) relative error max 2.5e-7; scale-factor invariance max 1.6e-14; worse than brute force max 2.4e-14 relative; max perpendicular stationarity offset 7.0e-8 on one near-degenerate resize case (distance matches brute force to 1e-15), 8.2e-10 with the original 28 iterations per seed.

### Group 2 — tests (Parallelizable: yes — single task)

- [x] Task 3. Test the new `Quadric` methods in `QuadricTest.java` _(java)_ — 14 new tests plus the Eberly external-validation test completed (QuadricTest 39 + DegenerateQuadricExceptionTest 4 = 43/43 green; full suite 4071 green); Quadric 96.2% line / 91.1% branch coverage, DegenerateQuadricException 100% line; no new Checkstyle/PMD/CPD/SpotBugs issues, no line over 120 chars; license headers compliant; Javadoc N/A (test-only change).
  - [x] Task 3.1. Known cases: unit sphere (outside, inside, on it, at center), axis-aligned ellipsoid with analytic
    answers on the axes, circular paraboloid, one- and two-sheet hyperboloids, elliptic cylinder, rotated/translated
    ellipsoid built with `setParametersFromPoints`.
  - [x] Task 3.2. Property tests with randomized quadrics/points: closest point is locus (relaxed threshold),
    `getShortestDistance` equals `point.distanceTo(closest)`, no sampled locus point is closer, query point not mutated,
    invariance to scaling the quadric matrix by a nonzero factor and to size/position of the quadric.
  - [x] Task 3.3. Error cases: negative threshold -> `IllegalArgumentException`; degenerate quadric (cone, plane pair,
    single point) and imaginary ellipsoid -> `DegenerateQuadricException`.
  - [x] Task 3.5. External validation (reworded by user decision — the consulted sources have no numeric worked
    examples): derive expected values from Eberly's published formulas with an independent bisection solver, cite the
    source in a test comment, and cross-check against dense brute-force sampling plus local refinement; record the
    outcome for the PR description. Unblocked once Tasks 2.5-2.7 land. — implemented in QuadricTest.java: completed the existing Eberly test (renamed `getClosestPoint_whenEberlyEllipsoidAndGeneralPoints_matchesEberlyRootFindingAndBruteForce`; cites Eberly, Geometric Tools, section 3, and notes the source has no numeric worked examples) to also cross-check the Eberly bisection reference and the result against dense brute-force ray sampling + pattern-search refinement, plus stationarity and locus checks; the existing regression test `getClosestPoint_whenEberlyEllipsoidRegressionPoint_returnsStationaryPoint` kept as is. Also fixed the >120-char line in the random quadrics test. Outcome for the PR description (ellipsoid 3/2/1, 2000 query points inside/outside, 20 seeds x 100): closest point vs Eberly bisection max error 3.0e-14, distance vs Eberly 1.9e-15, Eberly vs brute force 4.4e-15, algorithm vs brute force 4.4e-15 (never larger by more than 4.4e-15); earlier 200-seed stress (60000 cases) max closest-point error 6.4e-14 vs Eberly bisection, 0 spurious DegenerateQuadricException. QuadricTest 39/39 green; group-validated (see Task 3).
  - [x] Task 3.4. Run via `Agent({subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\",
    args: \"QuadricTest,DegenerateQuadricExceptionTest\"}) ..."})` and `iru-java-coverage` for `Quadric`; coverage of
    the new code must be >= 80%. — 43/43 green; Quadric 96.2% line / 91.1% branch, DegenerateQuadricException 100% line (>= 80%).

### Group 3 — documentation and quality gates (Parallelizable: no — validates the finished result)

- [x] Task 4. Update documentation and changelog — CHANGELOG/whats-new entries, new "Distance from a point to a quadric" section with MathJax and 2 SVG figures, bibliography entries; Antora build, Pagefind index, nav dead-end and Mermaid checks pass.
  - [x] Task 4.1. `CHANGELOG.md` `[Unreleased] > Added`: entry for `Quadric.getClosestPoint`/`closestPoint`/
    `getShortestDistance` and `DegenerateQuadricException` (#42); mention in `whats-new.adoc`. — added to
    `CHANGELOG.md` and `docs/modules/ROOT/pages/whats-new.adoc` (Unreleased).
  - [x] Task 4.2. `conics-quadrics.adoc`: remove any note listing quadric distance/closest point as unimplemented and add
    "Distance from a point to a quadric" with MathJax equations (matrix/inhomogeneous form, Lagrange condition,
    diagonalisation, degree-6 polynomial in lambda, candidate selection, degenerate cases) and an API snippet. Run
    `/iru-update-docs`. — added `[#distance-to-quadric]` section (matrix form, Lagrange condition, Jacobi diagonalisation,
    degree-6 polynomial, Laguerre/bisection roots, Newton refinement, hard cases, canonical frame, degenerate cases,
    validation figures, API snippet) in `docs/modules/ROOT/pages/conics-quadrics.adoc`; replaced the "unimplemented
    internal notes" bullet in its References; Quadrics intro links to it; description/keywords updated; fixed the
    quadric expansion to `2dxy+2eyz+2fxz` to match `BaseQuadric`'s matrix layout. `/iru-update-docs` run.
  - [x] Task 4.3. Add bibliography entries for the consulted sources to `reference.adoc` and cite them with `xref:`. —
    new `bib-wikipedia-quadric`; `bib-eberly-point-ellipse` extended to the `Quadric` usage (section 3); both cited
    with `xref:` from conics-quadrics.adoc. Hartley & Zisserman not cited for this feature.
  - [x] Task 4.4. Create SVG figures in `docs/modules/ROOT/images/` (point, ellipsoid and closest point with the normal;
    cross-section showing stationary points), light/dark legible, referenced with `image::` and alt text. Build with
    `/iru-build-docs`. — added `docs/modules/ROOT/images/quadric-closest-point.svg` and
    `quadric-stationary-points.svg` (computed geometry, white background like the existing figures), referenced with
    `image::` and alt text; `/iru-build-docs` succeeded.
- [x] Task 5. Run quality gates _(java)_ — `mvn clean install` BUILD SUCCESS: 4071 tests, 0 failures/errors/skipped; Checkstyle 0, PMD 0, CPD 0, SpotBugs 0 findings (baseline 0); build-info.properties restored.
  - [x] Task 5.1. Via `iru-gate-runner`: `mvn clean install` equivalent (Checkstyle, PMD, CPD, SpotBugs) with no new
    findings; then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` (never commit it).
