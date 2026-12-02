# Implementation Plan

## Task summary

Add to `Conic` the ability to compute the shortest distance from a 2D point to the conic and the closest point of the
conic to a given point. This was previously a TODO comment at the end of `Conic.java`, removed in PR #38 (issue #37).
The other TODO on that comment (line-conic intersection, issue #41) is NOT part of this work and its comment must stay.

Choices made on the user's behalf (the issue does not specify them; follow existing `Conic`/`Triangle2D` conventions):
- API mirrors the `tangentLineAt`/`getTangentLineAt` families: `getClosestPoint(Point2D)` returns a new `Point2D`,
  `closestPoint(Point2D point, Point2D result)` writes into an existing one, and `getShortestDistance(Point2D)`
  returns the non-negative Euclidean distance (`point.distanceTo(closestPoint)`). Threshold overloads use
  `DEFAULT_LOCUS_THRESHOLD` by default and throw `IllegalArgumentException` if negative.
- Method: Lagrange-multiplier formulation on inhomogeneous coordinates. With `A = [[a, b], [b, c]]`, `g = (d, e)` the
  conic is `x'Ax + 2g'x + f = 0`; stationary points of `|x - p|^2` satisfy `(I + lambda*A) x = p - lambda*g`.
  Diagonalise `A = R diag(mu1, mu2) R'` (closed form 2x2), substitute into the constraint to get a polynomial in
  `lambda` (degree <= 4), solve it for its real roots, recover candidate points, keep the nearest. Handles ellipses,
  circles, parabolas and hyperbolas uniformly. Input point is NOT mutated (use `getInhomX/Y`, not `normalize()`).
- Special case: a circle with the query point at its center has infinitely many closest points; return any (the one
  along +x from the center) with distance `radius`.
- Degenerate conics (singular matrix, i.e. point / line pair) and conics with no real points (imaginary ellipse) have
  no well defined result: throw a new checked `DegenerateConicException` (new class, public API only extended).
- No `volatile`/synchronization (see `CLAUDE.md`); no Hungarian notation.
- **External validation and references (requested by the user):** the algorithm must be validated against external
  sources, not only against the repository's own tests, and every external source used to design/implement it must be
  cited both in the Javadoc of the new methods (`@see`/reference paragraph with author, title, year and URL/DOI when
  available) and in the Antora documentation (`reference.adoc` bibliography entry plus `xref:` citations, following
  the existing `bib-...` anchors convention). Candidate sources to research and confirm (do not cite one that was not
  actually consulted): D. Eberly, "Distance from a Point to an Ellipse, an Ellipsoid, or a Hyperellipsoid" (Geometric
  Tools); Hartley & Zisserman, "Multiple View Geometry in Computer Vision", 2nd ed., conic chapter (conic matrix
  notation); Lagrange-multiplier / quartic formulations from published point-to-conic references (e.g. Wikipedia /
  MathWorld "Quartic equation"/"Conic section" for equations).
- **Antora documentation (requested by the user):** the documentation must explain the concept, with the required
  equations (MathJax `stem:[...]`/`[stem]` blocks, as already used in `boxes-kdtrees.adoc` and
  `transformation-estimators.adoc`) and new SVG figures under `docs/modules/ROOT/images/` (same style as
  `conic-sections.svg`, `conic-dual.svg`).

Source: GitHub issue #40
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Add methods to `Conic` to compute the shortest distance from a 2D point to the conic" | Task 2, Task 3 |
| 2 | "...and the closest point on the conic to a given point" | Task 2, Task 3 |
| 3 | derived: degenerate/imaginary conics and negative thresholds are rejected with documented exceptions; the input point is not mutated | Task 1, Task 2, Task 3 |
| 4 | derived: results verified for circle, ellipse, parabola, hyperbola, points inside/outside/on the conic and at the circle center; closest point is locus and no other sampled locus point is closer; coverage stays >= 80% | Task 3 |
| 5 | derived: docs/changelog/TODO reflect the new feature (the #41 TODO is kept) and quality gates (Checkstyle, PMD, CPD, SpotBugs) still pass | Task 4, Task 5 |
| 6 | derived: the algorithm is validated against external sources (published formulas/worked examples and an independent reference computation) | Task 2.0, Task 3.5 |
| 7 | derived: the external sources used are cited in the Javadoc and in the Antora documentation | Task 2.2, Task 4.3 |
| 8 | derived: the Antora documentation contains the required equations and SVG figures to understand the concept | Task 4.2, Task 4.4 |

## Current code state

- `src/main/java/com/irurueta/geometry/Conic.java` (483 lines) extends `BaseConic` (fields `a..f`, matrix
  `[[a, b, d], [b, c, e], [d, e, f]]`, `DEFAULT_LOCUS_THRESHOLD = 1e-12`, `MIN_THRESHOLD = 0`). Has `isLocus`,
  `getConicType` (uses `b*b - a*c`), `getTangentLineAt`/`tangentLineAt` (instance getter + `xxx(result, threshold)`
  pair, throws `NotLocusException`). The TODO comment is at lines 480-482.
- Tests: `src/test/java/com/irurueta/geometry/ConicTest.java`.
- Docs: `docs/modules/ROOT/pages/conics-quadrics.adoc` (lines ~277-278 list the feature as unimplemented, together with
  the analogous `Quadric` TODO); `CHANGELOG.md` `[Unreleased] > Added`; `docs/modules/ROOT/pages/whats-new.adoc`.
- Dependencies available: `irurueta-algebra` (`Matrix`, decomposers), `irurueta-numerical`. Project type java-library
  (Maven, JUnit 5, JaCoCo). Precedent plan: `.archive/implementation_plan_39.md`.

## Implementation steps

### Group 1 — exception and algorithm (Parallelizable: no — Task 2 uses the exception from Task 1)

- [x] Task 1. Add `DegenerateConicException` _(java)_ — DegenerateConicException + DegenerateConicExceptionTest (100% coverage), Checkstyle/PMD/CPD/SpotBugs clean.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/DegenerateConicException.java`: checked exception
    extending `GeometryException` (check how `NotLocusException`/`ColinearPointsException` are declared and copy the
    pattern: constructors `()`, `(String)`, `(String, Throwable)`, `(Throwable)`, license header, Javadoc).
  - [x] Task 1.2. Add `DegenerateConicExceptionTest.java` mirroring `NotLocusExceptionTest`.
- [x] Task 2. Implement closest point / shortest distance in `Conic` _(java)_ — implemented in Conic.java; no new Checkstyle/PMD/CPD/SpotBugs findings; Conic tests are in Task 3 (Group 2); validated ad hoc against brute force on 500 random ellipses/parabolas/hyperbolas (max diff ~1e-6). Sources consulted: Eberly (Geometric Tools PDF), Wikipedia 'Conic section'; Hartley & Zisserman NOT consulted (not cited). Roots via irurueta-numerical LaguerrePolynomialRootsEstimator (no 4th-degree estimator exists).
  - [x] Task 2.0. Research and read the external sources (see "External validation and references" above); record for
    each one what was taken from it (equations, algorithm, worked example, test values) in a scratch note to be
    reused by Tasks 2.2, 3.5 and 4.3. Do not cite a source that was not actually consulted.
  - [x] Task 2.1. Check whether `irurueta-numerical` provides a polynomial root solver usable for degree <= 4
    (look for `PolynomialRootsEstimator` / `FirstDegree...`/`FourthDegreePolynomialRootsEstimator`); use it if
    present, otherwise solve the quartic through a closed-form/companion-matrix helper kept private in `Conic`.
  - [x] Task 2.2. Add to `Conic.java`:
    ```java
    public Point2D getClosestPoint(Point2D point) throws DegenerateConicException
    public Point2D getClosestPoint(Point2D point, double threshold) throws DegenerateConicException
    public void closestPoint(Point2D point, Point2D result, double threshold) throws DegenerateConicException
    public double getShortestDistance(Point2D point) throws DegenerateConicException
    public double getShortestDistance(Point2D point, double threshold) throws DegenerateConicException
    ```
    Throw `IllegalArgumentException` for negative thresholds and `DegenerateConicException` for a (relatively,
    scale-independent) singular matrix or a conic without real points. Full Javadoc on every method, including the equations used and a reference paragraph citing the external sources
    consulted in Task 2.0 (author, title, year, URL/DOI).
  - [x] Task 2.3. Remove only the "shortest distance ... (GitHub issue #40)" line of the trailing TODO comment; keep
    the #41 line.
  - [x] Task 2.4. Compile (`mvn -q -o compile -Dquality.skip=true`).

### Group 2 — tests (Parallelizable: yes — single task)

- [x] Task 3. Test the new `Conic` methods in `ConicTest.java` _(java)_ — 11 tests added to ConicTest (25 pass with DegenerateConicExceptionTest); Conic line 94.1%/branch 86.4%, new methods 90-100%; Checkstyle 0 violations, PMD/SpotBugs/CPD clean (mvn verify BUILD SUCCESS). Eberly (Geometric Tools) ellipse examples reproduced; cross-checked against dense brute-force sampling (ellipses, parabolas, hyperbolas), agreement within 1e-3; numpy/scipy not used.
  - [x] Task 3.1. Known cases: unit circle (outside, inside, on it, at center), axis-aligned ellipse (points on the
    axes where the answer is analytic), parabola `y = x^2` with a known point, hyperbola `xy = 1`, rotated/translated
    ellipse built with `setParametersFromPoints`.
  - [x] Task 3.2. Property tests with randomized conics/points: the closest point is locus (`isLocus` within a
    relaxed threshold), `getShortestDistance` equals `point.distanceTo(closest)`, and no point sampled on the conic
    is closer than the returned distance (up to tolerance); the query point is not mutated; results are invariant
    to scaling the conic by a nonzero factor.
  - [x] Task 3.3. Error cases: negative threshold -> `IllegalArgumentException`; degenerate conic (line pair, single
    point) and imaginary ellipse -> `DegenerateConicException`.
  - [x] Task 3.5. External validation: reproduce at least two worked examples / numeric results published in the
    external sources from Task 2.0 (e.g. Eberly's ellipse examples) as test cases with the published expected values
    (cite the source in a test comment), and cross-check the implementation against an independent reference
    (brute-force dense sampling of the conic plus local refinement, and, if available offline, a one-off comparison
    against `numpy`/`scipy.optimize` or Geometric Tools results; record the comparison outcome in the PR description).
  - [x] Task 3.4. Run with `Agent({subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\",
    args: \"ConicTest,DegenerateConicExceptionTest\"}) ..."})` and `iru-java-coverage` for `Conic`; coverage of the
    new code must be >= 80%.

### Group 3 — documentation and quality gates (Parallelizable: no — validates the finished result)

- [x] Task 4. Update documentation and changelog — CHANGELOG, whats-new, conics-quadrics.adoc (new section with MathJax), reference.adoc (Eberly + Wikipedia 'Conic section' only; H&Z/MathWorld not cited), 2 SVGs (conic-closest-point.svg, conic-normals.svg); Antora site build succeeded, Pagefind indexed.
  - [x] Task 4.1. `CHANGELOG.md` `[Unreleased] > Added`: entry for `Conic.getClosestPoint`/`closestPoint`/
    `getShortestDistance` and `DegenerateConicException` (#40).
  - [x] Task 4.2. `docs/modules/ROOT/pages/conics-quadrics.adoc`: replace the "unimplemented" note (lines ~277-278)
    so it no longer lists Conic distance/closest point (keep the line-intersection #41 and `Quadric` items), and add
    a section "Distance from a point to a conic" explaining the concept and the algorithm with MathJax equations: the
    conic in matrix/inhomogeneous form, the constrained minimization, the Lagrange stationarity condition, the
    diagonalisation of `A`, the resulting quartic in lambda, candidate selection, and the special/degenerate cases;
    plus API usage snippet. Mention it in `whats-new.adoc`. Run `/iru-update-docs` for this.
  - [x] Task 4.3. Add the bibliography entries for the consulted external sources to `reference.adoc` (existing
    `bib-...` anchor convention) and cite them with `xref:` from the new section.
  - [x] Task 4.4. Create SVG figures in `docs/modules/ROOT/images/` (styled like `conic-sections.svg`/
    `conic-dual.svg`, legible in light/dark): (1) a point P, a conic and its closest point with the normal
    (P - X) parallel to the gradient at X; (2) an ellipse with the up-to-four stationary (normal) points from P, with
    the closest and farthest highlighted. Reference them with `image::` and alt text. Build the site with
    `/iru-build-docs` to check equations and images render.
- [x] Task 5. Run quality gates _(java)_ — mvn clean install BUILD SUCCESS; Checkstyle/PMD/CPD/SpotBugs 0 findings (baseline 0); build-info.properties restored.
  - [x] Task 5.1. Via `iru-gate-runner`: `mvn clean install` equivalent (`iru-java-code-quality`: Checkstyle, PMD,
    CPD, SpotBugs) with no new findings; then `git checkout --
    src/main/resources/com/irurueta/geometry/build-info.properties` (never commit it).
