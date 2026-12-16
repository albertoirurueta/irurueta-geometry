# Implementation Plan

## Task summary

`irurueta-geometry-io` (albertoirurueta/irurueta-geometry-io#37) splits OBJ/PLY polygon faces into triangles and needs,
for every face, a **boundary-preserving** triangulation that also returns the **vertex indices** of each triangle, a
public **convexity test** to choose a method per face, and ideally a shared **automatic** method. Today only
`triangulate(Polygon)` keeps the polygon boundary and it returns no indices; the list overloads of the point-cloud
methods treat the vertices as an unordered point set and fill concavities. This ticket (GitHub issue #109) adds:

1. `triangulate(Polygon3D, List<int[]>)` / `triangulate(Polygon2D, List<int[]>)` on `Triangulator3D` / `Triangulator2D`
   and every subclass (required).
2. Public `Polygon2D.isConvex(...)` / `Polygon3D.isConvex(...)` (required).
3. `TriangulatorMethod.AUTOMATIC_TRIANGULATOR` with `AutomaticTriangulator2D` / `AutomaticTriangulator3D` (optional,
   included).
4. Smallest interior angle and aspect ratio on `Triangle2D` / `Triangle3D` (optional, included).
5. `TriangulatorMethod` Javadoc typo fix, Antora docs, what's new and changelog.

Source: GitHub issue #109
Base branch: develop
Evidence: none

Choices made with the user:
- Both optional items (automatic selection, triangle quality measures) are **in scope**.
- Automatic selection is a new enum constant **`AUTOMATIC_TRIANGULATOR`** (appended last, keeping existing ordinals)
  backed by new classes `AutomaticTriangulator2D` / `AutomaticTriangulator3D`, so it works with `create(method)` and
  `Polygon2D/3D.setTriangulatorMethod`.

Choices made on the user's behalf (challenge them in review):
- **Adding abstract methods** to the public abstract `Triangulator2D` / `Triangulator3D` is an API break for external
  subclasses; the ticket explicitly requests it ("`public abstract` ... implemented by every subclass"), so it is
  allowed. The existing `triangulate(Polygon)` overloads become thin delegates to `triangulate(polygon, null)` to avoid
  duplication (behaviour unchanged).
- **Convexity is strict**, the same rule as the package-private `DelaunayTriangulator2D.isConvex` it replaces: every
  corner must turn to the same side with `|cross| > threshold * |e1| * |e2|` (the threshold is a **relative** tolerance
  on the sine of the turning angle), and the total turning must be exactly one turn (rejects self-intersecting /
  star-shaped boundaries). Hence consecutive **colinear** (or repeated) vertices make a polygon **not convex**; fewer
  than 3 vertices, non-finite coordinates or points at infinity → `false`. Negative threshold →
  `IllegalArgumentException` (same `MIN_THRESHOLD` check as `isInside`/`isLocus`). Both orientations (CW/CCW) count as
  convex. `isConvex()` (no args) uses `DEFAULT_THRESHOLD` (1e-9). The Delaunay triangulators keep calling it with their
  own `RELATIVE_TOLERANCE` (1e-12), so their behaviour does not change.
- **3D convexity** projects onto the plane orthogonal to the Newell normal with the existing package-private
  `PlanarProjection(List<Point3D>)`, exactly as `DelaunayTriangulator3D.triangulate(Polygon3D)` does, so "convex" means
  the same thing as in that triangulator. Non-planar polygons are judged on that projection (documented: strongly
  non-planar polygons may be reported convex while their 3D triangulation is not flat). A degenerate polygon (zero Newell
  normal, e.g. all colinear) → `false` (catch the `TriangulatorException` thrown by `PlanarProjection`).
- **Indices contract** of the new overloads = the existing list overload contract: the list is cleared first, one
  `int[3]` per returned triangle (same order), referring to positions in `polygon.getVertices()`; nothing stored when
  `null`. Point-cloud methods (`ConvexHull`, `AlphaShape`, `Cocone`) delegate to their existing
  `ConstrainedDelaunayTriangulator*` field, as their `triangulate(Polygon)` already does.
- **Automatic rules** (ticket table): 3 vertices → the triangle as is (indices `{0,1,2}`); 4 vertices → split along the
  diagonal that maximises the smallest interior angle of the two triangles, and for a concave quad the only valid
  diagonal, the one through the reflex vertex; convex with n > 4 → `DelaunayTriangulator*`; otherwise →
  `ConstrainedDelaunayTriangulator*`; any `TriangulatorException` from those → retry with `VanGoghTriangulator*` (and
  rethrow if that fails too). The list overloads of the automatic triangulators treat the vertices as an **ordered
  polygon** (like the constrained method), since per-polygon selection only makes sense for a boundary.
- **Quality measures**: `getSmallestAngle()` (radians, computed with `atan2(|cross|, dot)` per corner for robustness;
  `0` for a degenerate triangle) and `getAspectRatio()` = circumradius / (2 × inradius) = `abc / (8 (s-a)(s-b)(s-c))`
  from side lengths (1 for an equilateral triangle, grows as quality degrades, `Double.POSITIVE_INFINITY` for a
  degenerate triangle), plus static overloads taking a triangle or three vertices. The side-length formula works the
  same in 2D and 3D, so `Triangle3D` (which has no circle helpers) needs no circumsphere code. No irurueta dependency
  offers these (checked: they are plain geometry, not algebra/numerical utilities).
- `DEFAULT_TRIANGULATOR_METHOD` stays `VAN_GOGH_TRIANGULATOR` everywhere; no other public API changes.
- The "released as a snapshot" criterion is met by the existing `develop.yml` workflow, which runs
  `mvn deploy` of `1.7.0-SNAPSHOT` to Maven Central snapshots on every push to `develop` (i.e. when this PR is merged);
  nothing to implement here.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`Triangulator3D` and `Triangulator2D` have a polygon overload that returns indices. For every `TriangulatorMethod`, concave polygons keep their boundary (no triangle outside the polygon) and the indices match the returned triangles." | unit tests `Triangulator2DTest`, `Triangulator3DTest` (parameterized over `TriangulatorMethod.values()`) plus each triangulator's test class | Task 4, Task 5, Task 6 | text |
| 2 | "`Polygon2D` and `Polygon3D` have public convexity tests, with tests for convex, concave, colinear and non-planar input." | unit tests `Polygon2DTest`, `Polygon3DTest` | Task 1 | text |
| 3 | "(Optional) Automatic selection and triangle quality measures, with tests." | unit tests `AutomaticTriangulator2DTest`, `AutomaticTriangulator3DTest`, `Triangle2DTest`, `Triangle3DTest`, `TriangulatorMethodTest` | Task 2, Task 6 | text |
| 4 | "`TriangulatorMethod` Javadoc typos fixed." | code review of `TriangulatorMethod.java`; `mvn clean install` (Javadoc) | Task 3, Task 8 | none |
| 5 | "Documentation page \"Triangles and Polygons\" updated with the new methods." | `/iru-update-docs`, Antora build | Task 7 | none |
| 6 | "Released as a snapshot so albertoirurueta/irurueta-geometry-io#37 can use it." | `develop.yml` deploys `1.7.0-SNAPSHOT` on merge to `develop`; check the full build passes | Task 8 | none |
| 7 | derived: `mvn clean install` passes (tests, ≥ 80 % coverage of new code, Checkstyle, PMD, CPD, SpotBugs, Javadoc). | full build | Task 8 | text |

## Current code state

All code is in `src/main/java/com/irurueta/geometry/` (tests in `src/test/java/com/irurueta/geometry/`), Java 21, Maven,
single module. Conventions from `CLAUDE.md`: no `m` prefixes, members ordered public → private, `final var` locals,
test names `method_whenCondition_expectedResult`, package-private tests, no `volatile`, every constructor documented.

- **`Triangulator2D` / `Triangulator3D`** (abstract): `MIN_VERTICES = 3`, `DEFAULT_TRIANGULATOR_METHOD`, abstract
  `getMethod()`, `triangulate(Polygon)`, `triangulate(List<Point>)`, `triangulate(List<Point>, List<int[]> indices)`, and
  `static create()` / `create(TriangulatorMethod)` (arrow `switch`, Van Gogh `default`; in 2D `CONVEX_HULL` and `COCONE`
  map to `DelaunayTriangulator2D`).
- **Subclasses and how `triangulate(Polygon)` works today** (the new overload follows the same path with `indices`):
  - `VanGoghTriangulator2D/3D`: `internalTriangulate(new ArrayList<>(vertices), null, vertices)`; the list overload
    already passes `indices` through.
  - `DelaunayTriangulator2D`: `triangulatePolygon(polygon.getVertices(), null)` (package-private; convex → pure
    Delaunay, else `constrainedTriangulator.triangulate(vertices, indices)`). Package-private static
    `isConvex(List<Point2D>)` at line 208 (strict test with `RELATIVE_TOLERANCE = 1e-12`); also used through
    `ProjectedTriangulation.triangulatePolygon`.
  - `DelaunayTriangulator3D`: `ProjectedTriangulation.triangulatePolygon(triangulator2D, polygon.getVertices(), null)`
    — boundary preserving, indices already computed internally.
  - `ConstrainedDelaunayTriangulator2D/3D`: `triangulate(polygon.getVertices(), null)`; list overloads already preserve
    the boundary and fill indices.
  - `AlphaShapeTriangulator2D`, `ConvexHullTriangulator3D`, `AlphaShapeTriangulator3D`, `CoconeTriangulator3D`:
    `polygonTriangulator.triangulate(polygon)` where `polygonTriangulator` is a `ConstrainedDelaunayTriangulator*`.
- **`ProjectedTriangulation`** (package-private): `triangulate(...)` and `triangulatePolygon(...)` map 2D triangles back
  to 3D, clearing and filling `indices` when non-null.
- **`PlanarProjection`** (package-private): constructor `PlanarProjection(List<Point3D>)` uses the Newell normal, throws
  `TriangulatorException` for < 3 vertices, points at infinity or a degenerate (zero normal) polygon; `project(points)`
  returns `List<Point2D>`; `fitPlane(points)` for unordered sets.
- **`Polygon2D` / `Polygon3D`**: `DEFAULT_THRESHOLD = 1e-9`, `MIN_THRESHOLD = 0.0`, `MIN_VERTICES = 3`,
  `getVertices()`, triangulation via `Triangulator*.create(triangulatorMethod)`; threshold methods throw
  `IllegalArgumentException` when `threshold < MIN_THRESHOLD`. No convexity method.
- **`Triangle2D` / `Triangle3D`**: area, perimeter, center, `isInside`, closest point; `Triangle2D` also
  `circumscribedCircle` / `inscribedCircle`. No angle or quality methods.
- **`TriangulatorMethod`**: `VAN_GOGH_TRIANGULATOR` (Javadoc typo "Trangulator using Vang Gogh"), `DELAUNAY_TRIANGULATOR`,
  `CONSTRAINED_DELAUNAY_TRIANGULATOR`, `CONVEX_HULL_TRIANGULATOR`, `ALPHA_SHAPE_TRIANGULATOR`, `COCONE_TRIANGULATOR`.
  `TriangulatorMethodTest` asserts every `valueOf`.
- **Docs**: `docs/modules/ROOT/pages/triangles-polygons.adoc` (sections "Polygon2D / Polygon3D", "Projecting to 2D",
  "Constrained variant", "How the methods are selected" with a mermaid flowchart, "Circumscribed and inscribed
  circles", "Selection, fallbacks and examples", "Key classes"), `whats-new.adoc` and `CHANGELOG.md` have
  `Unreleased` sections.
- Precedent: `.archive/implementation_plan_82.md` (truly 3D triangulators across the whole `Triangulator` family) for
  task granularity and the per-class delegation pattern.

## Implementation steps

### Group 1 — Building blocks (Parallelizable: yes)

- [x] Task 1. Public convexity tests on `Polygon2D` / `Polygon3D` _(java)_ — tests in Polygon2DTest/Polygon3DTest (new isConvex code fully covered; Polygon2D 88%, Polygon3D 94% line); full `mvn clean install` clean.
  - [x] Task 1.1. In `Polygon2D.java` add `public static boolean isConvex(final List<Point2D> vertices, final double threshold)`
    moving the algorithm of `DelaunayTriangulator2D.isConvex` (line 208) and replacing its fixed `RELATIVE_TOLERANCE`
    with `threshold`; return `false` for `null`/fewer than `MIN_VERTICES` vertices, points at infinity or non-finite
    coordinates; throw `IllegalArgumentException` if `threshold < MIN_THRESHOLD`. Add instance methods
    `isConvex(final double threshold)` and `isConvex()` (uses `DEFAULT_THRESHOLD`). Javadoc documents the strict rule
    (colinear/repeated consecutive vertices → not convex, both orientations accepted, single winding required) and
    links the docs page.
  - [x] Task 1.2. Make `DelaunayTriangulator2D.isConvex(List<Point2D>)` delegate to
    `Polygon2D.isConvex(vertices, RELATIVE_TOLERANCE)` (keep it package-private so existing callers/tests are
    unchanged), or remove it and update its callers, whichever keeps CPD clean.
  - [x] Task 1.3. In `Polygon3D.java` add `public static boolean isConvex(final List<Point3D> vertices, final double threshold)`:
    validate threshold, then `try { projected = new PlanarProjection(vertices).project(vertices); } catch
    (TriangulatorException e) { return false; }` and `return Polygon2D.isConvex(projected, threshold)`. Add
    `isConvex(double)` and `isConvex()`. Javadoc documents the Newell-plane projection (same as
    `DelaunayTriangulator3D`), non-planar behaviour and degenerate → `false`.
  - [x] Task 1.4. Tests in `Polygon2DTest` / `Polygon3DTest`: convex (triangle, square, regular n-gon in both
    orientations), concave (L-shape, arrow), colinear (square with a midpoint on an edge → false; all colinear → false),
    repeated vertex → false, star/self-intersecting pentagram → false, negative threshold → `IllegalArgumentException`,
    too few vertices / NaN → false; 3D: the same polygons rotated and translated into an arbitrary plane, a slightly
    non-planar convex quad (true) and a non-planar "folded" polygon whose projection is concave (false), degenerate
    colinear 3D vertices → false.
- [x] Task 2. Triangle quality measures on `Triangle2D` / `Triangle3D` _(java)_ — tests in Triangle2DTest/Triangle3DTest (new code fully covered); full `mvn clean install` clean.
  - [x] Task 2.1. In `Triangle2D.java` add `public static double smallestAngle(Point2D v1, Point2D v2, Point2D v3)`,
    `public static double smallestAngle(Triangle2D t)`, `public double getSmallestAngle()` (radians; each corner angle
    via `Math.atan2(|cross|, dot)` of its two edges; `0.0` when any edge has zero length) and
    `public static double aspectRatio(Point2D v1, Point2D v2, Point2D v3)`, `aspectRatio(Triangle2D)`,
    `getAspectRatio()` = `a*b*c / (8*(s-a)*(s-b)*(s-c))` with `s` the semi-perimeter (`1.0` equilateral,
    `Double.POSITIVE_INFINITY` when the denominator is `<= 0`). Javadoc gives the formula (R/(2r)) and its range.
  - [x] Task 2.2. Same API in `Triangle3D.java` with `Point3D` (3D cross product norm for the angles).
  - [x] Task 2.3. Tests in `Triangle2DTest` / `Triangle3DTest`: equilateral (π/3, ratio 1), right isosceles (π/4,
    ratio 1/(2(√2−1)) ≈ 1.2071), a thin sliver (small angle, large ratio), colinear/repeated vertices (0, +∞), and
    consistency of the 2D ratio with `getCircumscribedCircle().getRadius() / (2 * inscribedCircle(...).getRadius())`.
- [x] Task 3. Fix the `VAN_GOGH_TRIANGULATOR` Javadoc in `TriangulatorMethod.java`: "Triangulator using Van Gogh (aka ear
  cutting) algorithm." _(java)_ — Javadoc fixed in TriangulatorMethod.java; build clean.

### Group 2 — Polygon overload with indices (Parallelizable: yes)

Depends on Group 1 (`Polygon2D.isConvex` is used by `DelaunayTriangulator2D`). Tasks 4 and 5 touch disjoint files
(2D vs 3D classes and tests).

- [x] Task 4. `triangulate(Polygon2D, List<int[]>)` across the 2D family _(java)_ — tests in the 2D triangulator test classes and Triangulator2DTest (new code covered; classes 90-98% line); full `mvn clean install` clean.
  - [x] Task 4.1. `Triangulator2D.java`: add `public abstract List<Triangle2D> triangulate(Polygon2D polygon, List<int[]> indices) throws TriangulatorException`
    with Javadoc stating the contract (boundary preserved; list cleared first; one `int[3]` per triangle, in the same
    order, indices into `polygon.getVertices()`; `null` → not stored).
  - [x] Task 4.2. Implement in `VanGoghTriangulator2D` (`internalTriangulate(copy, indices, vertices)`),
    `DelaunayTriangulator2D` (`triangulatePolygon(polygon.getVertices(), indices)`), `ConstrainedDelaunayTriangulator2D`
    (`triangulate(polygon.getVertices(), indices)`) and `AlphaShapeTriangulator2D`
    (`polygonTriangulator.triangulate(polygon.getVertices(), indices)`); make each existing `triangulate(Polygon2D)`
    delegate to `triangulate(polygon, null)`. Make sure Van Gogh clears `indices` first like the others (check
    `internalTriangulate`; fix if it appends).
  - [x] Task 4.3. Tests: in each 2D triangulator test class, `triangulate_whenPolygonAndIndices_...` for convex and
    concave polygons (indices count = triangles count, `triangles.get(i)` vertices equal `vertices.get(indices.get(i)[k])`,
    list cleared when pre-filled, `null` accepted). In `Triangulator2DTest` add a `@ParameterizedTest` over
    `TriangulatorMethod.values()` (via `Triangulator2D.create(method)`) on concave polygons (L-shape, comb/U-shape, both
    orientations where the method supports them): total triangle area equals `polygon.getArea()`, every triangle
    centroid is inside the polygon, and indices match.
- [x] Task 5. `triangulate(Polygon3D, List<int[]>)` across the 3D family _(java)_ — tests in the 3D triangulator test classes and Triangulator3DTest (classes 88-100% line); full `mvn clean install` clean (CPD boilerplate moved into concrete Triangulator3D delegates).
  - [x] Task 5.1. `Triangulator3D.java`: add the abstract `triangulate(Polygon3D polygon, List<int[]> indices)` with the
    same contract Javadoc.
  - [x] Task 5.2. Implement in `VanGoghTriangulator3D`, `DelaunayTriangulator3D`
    (`ProjectedTriangulation.triangulatePolygon(triangulator2D, polygon.getVertices(), indices)`),
    `ConstrainedDelaunayTriangulator3D`, `ConvexHullTriangulator3D`, `AlphaShapeTriangulator3D` and
    `CoconeTriangulator3D` (`polygonTriangulator.triangulate(polygon.getVertices(), indices)`); existing
    `triangulate(Polygon3D)` delegates to `triangulate(polygon, null)`; update class Javadocs that describe the overloads.
  - [x] Task 5.3. Tests: per-class tests as in Task 4.3 with 3D polygons in a tilted plane; in `Triangulator3DTest` a
    `@ParameterizedTest` over `TriangulatorMethod.values()` on concave planar polygons in an arbitrary plane: every
    triangle lies in the plane, total area equals `polygon.getArea()`, centroids inside the polygon
    (`polygon.isInside`), indices match.
  - [x] Task 5.4. Run the touched tests through the `iru-gate-runner` agent
    (`Agent({description: "Run triangulator tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"*Triangulator*Test\"}) ..."})`).

### Group 3 — Automatic triangulator (Parallelizable: yes)

Depends on Group 1 (`isConvex`, `smallestAngle`) and Group 2 (polygon overloads with indices). One task.

- [x] Task 6. `AUTOMATIC_TRIANGULATOR` with `AutomaticTriangulator2D` / `AutomaticTriangulator3D` _(java)_ — AutomaticTriangulator2D/3D (100% line, ~94-96% branch), TriangulatorMethod, Triangulator2D/3D.create; tests in AutomaticTriangulator2DTest/3DTest plus TriangulatorMethodTest, Triangulator2D/3DTest, Polygon2D/3DTest; full `mvn clean install` clean (Checkstyle, PMD, SpotBugs, Javadoc). CPD duplication with ConstrainedDelaunayTriangulator2D (delegating overloads) added to cpd-exclusions.txt.
  - [x] Task 6.1. `TriangulatorMethod.java`: append `AUTOMATIC_TRIANGULATOR` (last, keeping ordinals) with Javadoc
    listing the per-polygon rules.
  - [x] Task 6.2. New `AutomaticTriangulator2D extends Triangulator2D` (class Javadoc incl. the "not thread-safe"
    sentence and the docs link; documented public no-arg constructor; reused private
    `DelaunayTriangulator2D`, `ConstrainedDelaunayTriangulator2D`, `VanGoghTriangulator2D` fields).
    `getMethod()` → `AUTOMATIC_TRIANGULATOR`. All four `triangulate` overloads funnel into one private
    `triangulate(List<Point2D> vertices, List<int[]> indices)` that treats vertices as an ordered polygon:
    - fewer than 3 vertices → `TriangulatorException`;
    - 3 → single `Triangle2D` with indices `{0, 1, 2}`;
    - 4 → private `splitQuad`: candidate diagonals 0–2 (triangles 0,1,2 / 0,2,3) and 1–3 (0,1,3 / 1,2,3); a diagonal is
      valid when both triangles have the polygon's orientation (signed area sign equal to the quad's, non-zero);
      among valid ones pick the larger `min(smallestAngle(t1), smallestAngle(t2))`; no valid diagonal → fall through
      to the general rules;
    - `Polygon2D.isConvex(vertices, DelaunayTriangulator2D.RELATIVE_TOLERANCE)` → Delaunay, else constrained Delaunay
      (both through their list overloads with `indices`);
    - catch `TriangulatorException` from those → Van Gogh with `indices`.
  - [x] Task 6.3. New `AutomaticTriangulator3D extends Triangulator3D` with the same rules: quad split uses
    `Triangle3D.smallestAngle` and validates diagonals on the `PlanarProjection` of the quad (orientation check in 2D);
    convexity via `Polygon3D.isConvex(vertices, ...)`; Delaunay via `DelaunayTriangulator3D.triangulate(polygon, indices)`
    semantics (build a `Polygon3D` or call `ProjectedTriangulation.triangulatePolygon` directly), constrained via
    `ConstrainedDelaunayTriangulator3D`, fallback `VanGoghTriangulator3D`.
  - [x] Task 6.4. `Triangulator2D.create` / `Triangulator3D.create`: `case AUTOMATIC_TRIANGULATOR -> new AutomaticTriangulator2D()`
    (resp. 3D); update their Javadoc lists.
  - [x] Task 6.5. Tests: `AutomaticTriangulator2DTest`, `AutomaticTriangulator3DTest` (constructor/`getMethod`,
    triangle returned as is with indices `{0,1,2}`, convex quad picks the max-min-angle diagonal (e.g. a kite where one
    diagonal is clearly better), concave quad uses the reflex-vertex diagonal and stays inside, convex hexagon equals the
    Delaunay result, concave polygon equals the constrained result, fallback to Van Gogh exercised (e.g. a polygon the
    constrained method rejects, or by a package-private seam if none exists), indices contract, < 3 vertices throws);
    `TriangulatorMethodTest` `valueOf("AUTOMATIC_TRIANGULATOR")`; `Triangulator2DTest`/`Triangulator3DTest`
    `create(AUTOMATIC_TRIANGULATOR)` returns the new classes (the parameterized test from Tasks 4.3/5.3 now also covers
    it automatically); `Polygon2DTest`/`Polygon3DTest` triangulation with `setTriangulatorMethod(AUTOMATIC_TRIANGULATOR)`.

### Group 4 — Documentation (Parallelizable: yes)

- [x] Task 7. Update the docs (untagged; run `/iru-update-docs`, target antora) — triangles-polygons.adoc, whats-new.adoc, CHANGELOG.md updated; Antora build clean, 5 Mermaid diagrams pass.
  - [x] Task 7.1. `docs/modules/ROOT/pages/triangles-polygons.adoc`: a "Convexity test" subsection under
    "Polygon2D / Polygon3D" (strict rule, relative threshold, colinear and non-planar handling, Newell projection);
    the `triangulate(polygon, indices)` overload and its contract (with a short Java example mapping triangles back to
    file indices); an "Automatic method" subsection with the rule table and the mermaid flowchart in "How the methods
    are selected" extended with `AUTOMATIC`; a "Triangle quality" subsection (smallest angle, aspect ratio R/(2r) with the
    side-length formula in `stem:`); "Key classes" lists `AutomaticTriangulator2D/3D`.
  - [x] Task 7.2. `docs/modules/ROOT/pages/whats-new.adoc` and `CHANGELOG.md` `Unreleased`: ✨ entries for the indices
    overload, convexity tests, automatic method and quality measures, linking issue #109.

### Group 5 — Final validation (Parallelizable: yes)

- [x] Task 8. Full build _(java)_
  - [x] Task 8.1. Through the `iru-gate-runner` agent run `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs,
    Javadoc with `failOnWarnings`) and `mvn javadoc:javadoc -Dshow=private`; check ≥ 80 % JaCoCo coverage of the new
    and changed classes (`iru-java-coverage`). Fix every finding.
  - [x] Task 8.2. Revert the regenerated `src/main/resources/com/irurueta/geometry/build-info.properties`
    (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).
  - [x] Task 8.3. Confirm `pom.xml` is still `1.7.0-SNAPSHOT` so the `develop.yml` deploy publishes the snapshot that
    irurueta-geometry-io#37 consumes once merged.
