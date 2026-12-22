# Implementation plan: mesh simplification (#143)

## Task summary

Meshes from dense reconstructions and scans have far more triangles than their shape needs. Goal: add to
`com.irurueta.geometry.mesh` an abstract `MeshSimplifier` with a factory, a quadric error edge-collapse implementation
(Garland and Heckbert) and a faster vertex clustering implementation. Both work on `TriangleMesh3D` (#141), leave the
input unchanged, are deterministic, report progress, can be cancelled, and return a result with counts and the measured
error.

Source: GitHub issue #143
Base branch: develop
Evidence: text; target: pr

Choices made with the user:
- **Vertex clustering and stop conditions.** If a cell size is set it is used as is, and also setting any stop condition
  makes `simplify` throw `IllegalArgumentException`. Without a cell size, the simplifier searches the cell size that
  meets the stop conditions, so both methods are interchangeable through `MeshSimplifier.create(method)`.
- **All split vertices are seams.** Edge collapse joins vertices at exactly the same position for the geometry. Any
  attribute difference between them (texture coordinates, normals or colours) is kept as a seam whose sides collapse
  together, so no crack opens. Vertices equal in position and in every attribute are merged.

Choices made on the user's behalf (challenge them in review):
- **The maximum error is a real distance, not the quadric cost.** The quadric cost only orders the collapses. When a
  maximum error is set, every original vertex is assigned to a triangle of the current surface, and a collapse is rejected
  if any affected original vertex would be farther than the limit from the changed triangles. This makes "never exceeded"
  true by construction.
- **Reported distances are exact.** They are measured at the end from each original vertex used by a non-degenerate
  triangle to the closest point of the simplified surface. Vertices that no triangle uses are ignored and dropped.
- **Stop conditions are nullable** (`null` = not set, like `setSeed(Long)`). Count and ratio together: the larger
  resulting count applies (first limit reached). Absolute and relative error together: the smaller applies.
  `targetRatio` gives `floor(ratio * triangles)`. A target below what the topology allows ends at the smallest valid mesh.
- **Edge flips as a fallback.** Collapsing alone cannot meet AC3 with a locked boundary: a prototype always ended with one
  interior vertex joined to all 400 boundary vertices and no valid collapse. When the queue is exhausted, coplanar edges
  around such vertices are flipped to lower their degree, and collapsing resumes.
- **Cancellation:** `cancel()` is called from the listener, and `simplify` throws the new checked
  `MeshSimplifierCancelledException`. There are no `volatile` fields or cross-thread use (`CLAUDE.md`). Setters throw
  `com.irurueta.geometry.estimators.LockedException` while running, like the estimators.
- **Defaults:** maximum normal deviation 60 degrees, boundary and seam penalty weight 10, boundary and seam not locked,
  progress delta 0.05.
- **Test names follow Checkstyle** (`method_whenCondition_expectedResult`). The ticket's names are mapped below.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R2, R3, R8). An icosphere of radius 1 with 20 480 triangles simplified with ratio 0.1 has at most 2 048 triangles, every result vertex is at a distance from the centre between 0.99 and 1.01, and the reported maximum distance is at most 0.01" (ticket test `sphereKeepsShape`) | unit test `QuadricEdgeCollapseMeshSimplifierTest#simplify_whenSphereAndRatio_keepsShape` | Task 2, Task 3, Task 4, Task 6 | text |
| 2 | "AC2 (R2). The same icosphere with a maximum error of 0.001 and no target count ends with fewer triangles than the input and a reported maximum distance of at most 0.001. With target count 100 and maximum error 0.001 together, the result has more than 100 triangles because the error limit is reached first" (ticket test `maximumErrorIsNeverExceeded`) | unit tests `simplify_whenMaximumErrorOnly_neverExceedsIt`, `simplify_whenTargetAndMaximumError_stopsAtError` | Task 2, Task 6 | text |
| 3 | "AC3 (R3, R5). A flat unit square made of 100×100 quads (20 000 triangles) with locked boundary and maximum error 1e-9 keeps its 400 boundary vertices, has no interior vertex left, surface area 1 (tolerance 1e-9) and reported maximum distance at most 1e-9. With the boundary penalty at its default weight instead of the lock, and target count 2, it ends with 2 triangles and area 1 (tolerance 1e-6)" (ticket test `flatSquare`) | unit tests `simplify_whenFlatSquareAndLockedBoundary_removesInteriorVertices`, `simplify_whenFlatSquareAndPenalizedBoundary_returnsTwoTriangles` | Task 4, Task 6 | text |
| 4 | "AC4 (R4). A unit cube with each face subdivided into 10×10 quads (1 200 triangles), simplified with maximum error 1e-9, ends with at most 20 triangles, volume 1 (tolerance 1e-9), and remains closed and manifold with all normals pointing outwards" (ticket test `cubeStaysClosedAndOriented`) | unit test `simplify_whenSubdividedCube_staysClosedAndOriented` | Task 3, Task 6 | text |
| 5 | "AC5 (R6). On the flat square of AC3 with texture coordinates equal to (x, y) and colours equal to (x, y, 0), after simplifying to 200 triangles every vertex still has texture coordinates and colour equal to its position within 1e-6. On a square split by a texture seam along x = 0.5, the seam line is still made only of edges at x = 0.5 after simplifying to 200 triangles" (ticket test `attributesAndSeams`) | unit tests `simplify_whenFlatSquareWithAttributes_keepsThemConsistent`, `simplify_whenTextureSeam_keepsSeamLine` | Task 3, Task 6 | text |
| 6 | "AC6 (R7). Vertex clustering of the icosphere of AC1 with cell size 0.25 gives fewer than 2 000 triangles, no degenerate triangle, and every result vertex within 0.25 of the unit sphere" (ticket test `sphere`) | unit test `VertexClusteringMeshSimplifierTest#simplify_whenSphereAndCellSize_reducesTriangles` | Task 5 | text |
| 7 | "AC7 (R9). Two runs with the same mesh and configuration return equal arrays; the input arrays are unchanged; the listener receives progress values that never decrease and end at 1.0; cancelling from the listener ends the run with the cancellation exception of the class" (ticket test `deterministicListenerAndCancel`) | `MeshSimplifierTest`, for both methods: `simplify_whenRunTwice_returnsEqualArrays`, `simplify_whenCalled_leavesInputUnchanged`, `simplify_whenListener_reportsIncreasingProgress`, `simplify_whenCancelledFromListener_throwsMeshSimplifierCancelledException` | Task 1, Task 7 | text |
| 8 | "AC8 (R10). Ratio 1.5, ratio -0.1, target count -1, maximum error -1 and a configuration with no stop condition each throw `IllegalArgumentException`; a mesh with three triangles sharing one edge is simplified without throwing" (ticket test `invalidConfigurationAndNonManifoldInput`) | `MeshSimplifierTest`: one test per invalid value (`setTargetRatio_whenGreaterThanOne_...`, etc.), `simplify_whenNoStopCondition_throwsIllegalArgumentException`, `simplify_whenThreeTrianglesShareAnEdge_doesNotThrow` | Task 1, Task 3, Task 7 | text |
| 9 | "AC9 (R1). `MeshSimplifier.create(method)` returns the implementation of each method and `getMethod()` returns that method" (ticket test `create`) | `MeshSimplifierTest#create_whenMethod_returnsImplementation` | Task 7 | text |
| 10 | "AC10 (R3). A grid mesh of 200 000 triangles is simplified to 10% in under 20 s on the CI runner" (ticket test `largeMesh`) | unit test `simplify_whenLargeMesh_finishesInTime` with `@Timeout(20)` | Task 6 | text |
| 11 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `mesh-simplification.adoc` (new, added to `nav.adoc`), `whats-new.adoc` (update); content: equations (quadric error of a vertex, optimal position, cost of a collapse), workflow (collapse loop and rejection rules), configuration (table of stop conditions and options with defaults), api (examples for each stop condition), figures (a mesh at 100%, 50%, 10% and 1% of its triangles); formats: Mermaid for diagrams, SVG for figures, MathJax for equations. Verification: automated-test — the documentation build reports no warnings and the new page is in `nav.adoc`." | `/iru-update-docs`, then `npm run build` and `npm run validate:mermaid` in `docs/` with no warnings | Task 8 | none |

## Current code state

- **`TriangleMesh3D`** (`src/main/java/com/irurueta/geometry/mesh/TriangleMesh3D.java`):
  - Arrays: `coordinates` (`double`), `indices`, optional `normals` (`double`), `colors` (`float`, `colorComponents` 1 to
    4), `textureCoordinates` and `textureCoordinates2` (`float`). Getters return copies: read them **once** per run.
  - The 7-argument constructor `(coordinates, indices, normals, colors, colorComponents, textureCoordinates,
    textureCoordinates2)` validates and copies.
  - Useful in tests: `getArea()`, `getTriangleArea(int)`, `getSignedVolume()`, `isClosed()`, `isManifold()`,
    `getTriangleNormals()`, `getEdges()`, `getNumberOfBoundaryEdges()`.
  - Adjacency (`TriangleMeshAdjacency`, package-private) is immutable, so it cannot support collapses. Edge collapse needs
    its own mutable connectivity (Task 3).
- **`MeshCleaner` / `MeshCleaningResult`**: style for results (record with a validating compact constructor), exact
  position keys (`PointKey`, adding `0.0` to turn `-0.0` into `0.0`) and attribute copying.
- **Factory pattern:** `Triangulator3D.create(TriangulatorMethod)`, `getMethod()`, `DEFAULT_TRIANGULATOR_METHOD`, and a
  `switch` with `default`.
- **Listener pattern:** `estimators/Point3DRobustEstimatorListener` (start, end, progress as `float`).
- **Exceptions:** checked ones extend `GeometryException` (for example `TriangulatorException`, with four constructors).
- **Distance:** `Triangle3D.getShortestDistance` measures to the **boundary** of a triangle only, not to its interior, so
  it cannot be reused. State this in the Javadoc of Task 2.
- **Dependencies checked:** irurueta-algebra 1.7.0, -numerical 1.8.0-SNAPSHOT and -sorting 1.4.2 have no priority queue,
  mesh connectivity or symmetric 3×3 solver. Use `java.util.PriorityQueue`. The 3×3 solve runs several times per edge, and
  `Utils.solve` allocates matrices and tests singularity with a tolerance that does not depend on the scale, so a closed
  form is written here with that reason in its Javadoc.
- **Tests:** `src/test/java/com/irurueta/geometry/mesh/MeshTestData.java` has cube, grid, two-cube and shared-edge
  (three triangles on one edge) fixtures.
- **Working tree:** `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them by hand.
- **Prototype:** a throwaway program that meets the numbers of AC1 to AC5 and AC10 was
  written before this plan (not kept). Its measurements: AC1 max distance 3.4e-3;
  AC2 4 260 triangles; AC3 398 triangles, then 2; AC4 12 triangles; AC10 about 1 s.

### Edge-collapse algorithm (reference for Tasks 3, 4 and 6)

1. **Join positions.** Vertices with equal coordinates become one *position vertex*. Equal position and equal attributes
   become one *wedge*. Each triangle corner stores a position vertex and a wedge. Triangles that repeat a position vertex
   are dropped. Attributes are interpolated in `double` and converted to `float` only in the output.
2. **Classify.** Edges by number of triangles: 1 = boundary, 2 = interior, 3 or more = non-manifold. An interior edge is a
   *seam* when its two triangles use different wedges at either end. These vertices are **fixed** (never move or
   disappear): ends of a non-manifold edge; vertices whose triangles do not form a single fan; vertices with more than two
   boundary edges; vertices with more than two wedges; vertices with seam edges, unless they have exactly two seam edges,
   two wedges and no boundary edge; vertices with two wedges and no seam edge. `lockBoundary` and `lockSeams` add boundary
   and seam vertices.
3. **Quadrics.** Coordinates are taken relative to the bounding box centre, so far-away meshes keep their precision. Each
   triangle adds the quadric of its plane, weighted by its area, to its three vertices. Each boundary and seam edge adds,
   per triangle, the plane that contains the edge and is perpendicular to the triangle, weighted by
   `weight * length²`.
4. **Placement of edge (p, q)**, candidates sorted by cost, stable order:
   - both fixed: no collapse; one fixed: its position only. A seam vertex joined to a non-seam vertex counts as fixed for
     that edge (it does not move); two seam vertices collapse only when the edge itself is a seam;
   - otherwise the optimal position, only when `det(A) > 1e-10 * (trace(A) / 3)³` and it lies within two edge lengths of the
     midpoint, plus both ends and the midpoint.
   - Costs below `1e-13 * trace(A) * diagonal²` are rounding noise and count as 0. Without this, flat areas are collapsed in
     random order.
5. **Queue** ordered by cost, squared edge length, lower vertex, higher vertex and candidate rank (deterministic). Entries
   carry the versions of both vertices and are ignored when stale. When a placement is rejected, the edge is queued again
   with its next candidate. When none is left the edge is stored as rejected, and is queued again when a collapse changes
   the neighbourhood of either end.
6. **Rejection rules** (in this order):
   - link condition: the edge has 1 or 2 triangles; the common neighbours of p and q are exactly the opposite vertices of
     those triangles; an interior edge does not join two boundary vertices; no pair of triangles would become the same
     (tetrahedron case); at least one triangle survives around the merged vertex;
   - normals: a surviving triangle becomes degenerate, or turns more than the maximum angle (triangles already degenerate
     are not checked);
   - maximum error: an original vertex assigned to a triangle around p or q is farther than the limit from every surviving
     changed triangle.
7. **Commit.** Wedges at p and q are paired through the one or two removed triangles, and each pair is interpolated with the
   parameter `t` (projection of the new position on the edge, clamped to 0..1). Normals are normalized again. Quadrics are
   added, fixed/boundary/seam flags are merged, seam edges of q become seam edges of p, and tracked vertices are
   reassigned to their closest changed triangle.
8. **Unstick.** When the queue is empty and the target is not reached, visit in index order the vertices that are not
   fixed, boundary or seam, have more than 3 triangles and lie in a flat neighbourhood (dot product of normals at least
   `1 - 1e-12`). Flip their edges while the flip creates no existing edge, degenerate triangle or turned normal, **and
   keeps every tracked vertex of both triangles within the maximum error**, reassigning them. Prototype bug to avoid:
   flipping without reassigning blocks the final collapse. Queue the edges of changed vertices again and resume. Stop when
   a pass removes no triangle.
9. **Output** in increasing index order of position vertices and wedges, and in the original order of triangles, keeping
   the corner order. Coordinates of vertices that never moved are bit-for-bit the original ones.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: no `m` prefixes, members ordered by visibility, `final var`, test names
  `methodBeingTested_whenCondition_expectedResult`, package-private tests, private helpers, no `volatile`, every
  constructor documented, `locked` reset in a `finally` block, license header (`Copyright (C) 2026 Alberto Irurueta Carro`).
  Class Javadoc states that instances are not thread-safe.
- Do not iterate over `HashMap`/`HashSet` where the order affects the result. Prefer primitive arrays in hot paths.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run tests for MeshSimplifierTest", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"MeshSimplifierTest\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — API and error measurement

Parallelizable: yes (separate files)

- [x] **Task 1. Add the simplifier API** _(java)_ — implemented (MeshSimplifier*, MeshSimplificationResult); tests in MeshSimplificationResultTest and MeshSimplifierCancelledExceptionTest (100% line coverage for both classes; MeshSimplifier and MeshSimplifierMethod are not covered until Task 7, as planned). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. `MeshSimplifierMethod.java`: enum `QUADRIC_EDGE_COLLAPSE`, `VERTEX_CLUSTERING`.
  - [x] Task 1.2. `MeshSimplifierListener.java`: `onSimplifyStart(MeshSimplifier)`, `onSimplifyEnd(MeshSimplifier)`,
    `onSimplifyProgressChange(MeshSimplifier, float progress)`. `onSimplifyEnd` is only called when the run succeeds.
  - [x] Task 1.3. `MeshSimplifierCancelledException.java` extends `GeometryException`, with the usual four constructors.
  - [x] Task 1.4. `MeshSimplificationResult.java`: record `(TriangleMesh3D mesh, int originalVertices, int
    originalTriangles, int vertices, int triangles, double maximumDistance, double meanDistance)`. The compact constructor
    rejects a `null` mesh, negative counts, and negative or `NaN` distances.
  - [x] Task 1.5. `MeshSimplifier.java` (abstract), without the factory (Task 7 adds it):

    ```java
    public abstract MeshSimplifierMethod getMethod();
    public final MeshSimplificationResult simplify(TriangleMesh3D mesh)
            throws LockedException, MeshSimplifierCancelledException
    public void cancel()                                   // only effective while running
    public boolean isLocked()
    // each with getter; null = not set; setters throw LockedException
    public void setTargetTriangles(Integer v)              // >= 0
    public void setTargetRatio(Double v)                   // 0..1
    public void setMaximumError(Double v)                  // >= 0, absolute
    public void setMaximumRelativeError(Double v)          // >= 0, fraction of the bounding box diagonal
    public void setListener(MeshSimplifierListener l)
    public void setProgressDelta(float v)                  // 0..1, DEFAULT_PROGRESS_DELTA = 0.05f
    protected void checkConfiguration()                    // throws IllegalArgumentException; no stop condition by default
    protected abstract MeshSimplificationResult doSimplify(TriangleMesh3D mesh) throws MeshSimplifierCancelledException;
    protected void notifyProgress(double progress) throws MeshSimplifierCancelledException
    ```

    - `simplify`: `null` mesh throws `NullPointerException`; checks lock, then configuration; clears the cancel flag; locks;
      calls the listener; resets `locked` in `finally`.
    - `notifyProgress` never decreases, honours the delta, always delivers a final 1.0 exactly once, and throws after the
      callback if cancelled. Cancelling from `onSimplifyStart` also ends the run.
    - Protected helpers compute the effective target count and the effective maximum error for a mesh.
    - `NaN` is rejected by every setter; failed setters leave the previous value.
  - [x] Task 1.6. Tests `MeshSimplificationResultTest` and `MeshSimplifierCancelledExceptionTest`. `MeshSimplifier` itself
    is tested in Task 7 through its implementations.

- [x] **Task 2. Measure distances to a surface** _(java)_ — `TriangleDistance.java`, `MeshSurfaceDistance.java`, `MeshTestData.java`; tests in TriangleDistanceTest (98.7% line, 86.4% branch) and MeshSurfaceDistanceTest (100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. `TriangleDistance.java` (package-private, static): squared distance from a point to a solid triangle
    given 9 coordinates in an array, by Voronoi region (Ericson, "Real-Time Collision Detection", 5.1.5). For the interior
    region use the distance to the plane, `(n · ap)² / |n|²`: interpolating the closest point lost up to 5e-9 on slivers in
    the prototype and broke the error limit. Degenerate triangles (point or segment) must give a finite, correct distance.
  - [x] Task 2.2. `MeshSurfaceDistance.java` (package-private): builds a bounding volume tree in primitive arrays over the
    triangles (median split of centroids on the longest axis) and returns the maximum and mean distance from a set of
    points. The query is a branch-and-bound search. It passes corners to `TriangleDistance` in the stored corner order, so
    the result is never above the distance tracked by Task 6. No points gives 0 and 0; no triangles gives positive infinity.
  - [x] Task 2.3. Tests: every region of the triangle, slivers and degenerate triangles; the tree against brute force on
    random points and triangles with a fixed seed.
  - [x] Task 2.4. Extend `MeshTestData` with: icosphere by subdivision level (level 5 = 20 480 triangles), subdivided cube
    (10×10 quads per face, shared vertices, outward), unit-square grid, the same grid with a texture seam at x = 0.5
    (duplicated vertices, texture shifted on one side) and a wavy height-field grid.

### Group 2 — Building blocks and clustering

Parallelizable: yes (separate files; every task only depends on Group 1)

- [x] **Task 3. Add `CollapseMesh`, the mutable connectivity** _(java)_ — `CollapseMesh.java`; tests in CollapseMeshTest (31 tests; 99.2% line, 95.9% branch). No Checkstyle/PMD/CPD/SpotBugs violations (`mvn clean verify`).
  - [x] Task 3.1. `CollapseMesh.java` (package-private): steps 1, 2, 6 (link condition only), 7 (connectivity, wedges and
    seams) and 9 of the algorithm above. Triangles around a vertex are kept in growable `int[]` lists. Suggested methods:
    `isFixed(v)`, `isBoundary(v)`, `isSeam(v)`, `isSeamEdge(p, q)`, `canCollapse(p, q)`, `collapse(p, q, position, t)`,
    `canFlip(u, r)`, `flip(u, r)`, `neighbors(v)`, `normal(t, movedVertex, position, result)`, `toMesh()`.
  - [x] Task 3.2. `CollapseMeshTest`: joining positions and merging equal wedges; repeated-index triangles; classification
    of boundary, seam, seam ends, non-manifold edge (`sharedEdgeIndices`) and two fans at one vertex; link condition on a
    tetrahedron, a single triangle and an interior edge between two boundary vertices; seam collapse keeping both sides
    joined; triangle-soup input; `toMesh()` without collapses equals the compacted input with all its attributes.

- [x] **Task 4. Add `ErrorQuadrics`** _(java)_ — `ErrorQuadrics.java`; tests in ErrorQuadricsTest (13 tests; 100% line and branch). No Checkstyle/PMD/CPD/SpotBugs violations (`mvn clean verify`).
  - [x] Task 4.1. `ErrorQuadrics.java` (package-private): 10 values per vertex in one `double[]`; add a weighted plane; add
    the quadric of one vertex to another; cost of merging two vertices at a position; optimal position in closed form with
    the relative determinant test of step 4 (returns `false` when not defined); noise threshold. Coordinates are relative
    to a centre given in the constructor.
  - [x] Task 4.2. `ErrorQuadricsTest`: cost equals the weighted sum of squared plane distances; three orthogonal planes give
    their intersection; one plane, two planes and parallel planes are not defined; results are equivalent after scaling by
    1e-6 and 1e6 and after moving 1e6 from the origin.

- [x] **Task 5. Add `VertexClusteringMeshSimplifier`** _(java)_ — `VertexClusteringMeshSimplifier.java`; tests in VertexClusteringMeshSimplifierTest (21 tests; 100% line, 98.7% branch). No Checkstyle/PMD/CPD/SpotBugs violations (`mvn clean verify`).
  - [x] Task 5.1. `VertexClusteringMeshSimplifier.java`: `setCellSize(Double)` (greater than 0 and finite, `null` = search).
    `checkConfiguration()`: a cell size together with any stop condition, or neither, throws `IllegalArgumentException`.
  - [x] Task 5.2. Clustering with a cell size: uniform grid from the minimum corner of the bounding box; the vertices used
    by triangles in a cell are replaced by their mean position. When the mesh has texture coordinates, the vertices of a
    cell that are not connected through edges inside the cell stay separate (same position, own averaged attributes), so
    the two sides of a texture seam are never averaged. Normals are averaged and normalized (zero when they cancel out),
    colours and texture coordinates averaged. Triangles whose corners share a cell, zero-area triangles and repeated
    triangles are removed. Output order follows the first original vertex.
  - [x] Task 5.3. Search without a cell size, by bisection on the logarithm of the size (fixed number of steps, at most 40):
    the smallest size whose count is at most the target; if its measured error is above the maximum error, or there is no
    target, the largest tested size whose measured error is within the limit. The count is not strictly monotonic, so only
    sizes that were tested and verified are returned. Sizes that remove every triangle are not valid. If no size meets the
    error, return the input without its degenerate triangles and unused vertices. If no size meets the target, return the
    coarsest valid mesh allowed by the error.
  - [x] Task 5.4. `VertexClusteringMeshSimplifierTest`: AC6 (row 6); search by count, by ratio, by error and by both; a
    texture seam on a cylinder is not averaged; attributes; empty mesh; cell size larger than the mesh; invalid cell sizes
    and combinations.

### Group 3 — Edge collapse

Parallelizable: yes (single task; needs Tasks 3 and 4)

- [x] **Task 6. Add `QuadricEdgeCollapseMeshSimplifier`** _(java)_ — `QuadricEdgeCollapseMeshSimplifier.java`, `EdgeCollapser.java` (added to keep the public class small), `CollapseErrorTracker.java`; tests in QuadricEdgeCollapseMeshSimplifierTest and CollapseErrorTrackerTest (line/branch coverage 100/100%, 98.4/94.7%, 100/95%). No Checkstyle/PMD/CPD/SpotBugs violations (`mvn clean verify`, 9271 tests pass) and no private Javadoc warnings. With `seamsLocked`, collapses that would remove one side of a seam are also rejected. With only a maximum error and an unlocked boundary, holes can shrink, as the error is measured from original vertices to the new surface.
  - [x] Task 6.1. Options with getters, setters and default constants: `boundaryLocked` (false), `boundaryWeight` (10, also
    used for seams, `>= 0`), `seamsLocked` (false), `maximumNormalDeviation` (radians, `PI / 3`, between 0 and `PI`).
  - [x] Task 6.2. The queue loop, placements and rejection rules (steps 3 to 7).
  - [x] Task 6.3. `CollapseErrorTracker.java` (package-private): the original vertices assigned to each triangle, with
    `test` and `commit` for collapses and flips. It is only created when a maximum error is set.
  - [x] Task 6.4. The edge-flip fallback (step 8).
  - [x] Task 6.5. Result with `MeshSurfaceDistance`. Progress is the fraction of triangles removed towards the target (or
    towards 0 without a target), checking for cancellation regularly even when no triangle is removed.
  - [x] Task 6.6. `QuadricEdgeCollapseMeshSimplifierTest` with the tests of rows 1 to 5 and 10, plus:
    - the locked flat square at 50×50, 37×20, 13×90 and 150×60, all with no interior vertex left;
    - AC3 and AC4 rotated, and moved 1e3 from the origin with the tolerance scaled;
    - locked boundary and seam vertices are found unchanged in the result; a cube with one normal per face keeps 24
      output vertices and stays closed by position; an open mesh with a hole keeps its hole;
    - relative error equals the equivalent absolute error; count and ratio together use the larger count; ratio 1 changes
      nothing; target 0 on a closed mesh ends with a valid closed mesh;
    - normal deviation: a smaller angle keeps at least as many triangles on the wavy grid;
    - empty mesh, only degenerate triangles, unused vertices, two separate components.

### Group 4 — Factory and common behaviour

Parallelizable: yes (single task; needs Tasks 5 and 6)

- [x] **Task 7. Add the factory and test the common behaviour** _(java)_ — factory in MeshSimplifier, documentation links, `package-info.java`; 53 tests in MeshSimplifierTest (MeshSimplifier 99.1% line, 94.6% branch; MeshSimplifierMethod 100% line). The factory `switch` covers every enum value, so it has no `default`. `mvn clean install` passes (9324 tests, 0 failures) with no Checkstyle/PMD/CPD/SpotBugs violations and no private Javadoc warnings.
  - [x] Task 7.1. In `MeshSimplifier`: `DEFAULT_METHOD = QUADRIC_EDGE_COLLAPSE`, `create()` and `create(method)`, with a
    `switch` as in `Triangulator3D`.
  - [x] Task 7.2. `MeshSimplifierTest` with the tests of rows 7 to 9, parameterized over both methods, plus: every setter
    throws `LockedException` when called from the listener; `isLocked()` is false after success, cancellation and an
    exception thrown by the listener; the instance can be used again after a cancellation; `cancel()` before a run has no
    effect.
  - [x] Task 7.3. Update `package-info.java` with the new classes and the link to the documentation page
    (`.../latest/mesh-simplification.html`). Add the same link to the class Javadoc of the three simplifiers.
  - [x] Task 7.4. Run the full `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, Javadoc) with no violation, then
    restore `build-info.properties`.

### Group 5 — Documentation

Parallelizable: yes (single task)

- [x] **Task 8. Document mesh simplification** — new `mesh-simplification.adoc` (in `nav.adoc`) and `mesh-simplification-levels.svg` (torus, 2048/1024/204/20 triangles); updated `whats-new.adoc`, `mesh-cleaning.adoc`, `meshes.adoc`, `nav.adoc` and `CHANGELOG.md`. `npm run build` with no warnings; `npm run validate:mermaid` passed (37 diagrams). No tests or coverage apply.
  - [x] Task 8.1. Run `/iru-update-docs` with target `antora`, pages `mesh-simplification.adoc` (new, in `nav.adoc` right
    after `mesh-cleaning.adoc`) and `whats-new.adoc` (Unreleased entry linking #143). Content: equations (quadric of a
    vertex, optimal position, cost of a collapse), a Mermaid workflow of the collapse loop and its rejection rules, a
    configuration table with every stop condition and option and its default, one Java example per stop condition, vertex
    clustering and its cell size search, and how seams, boundaries and non-manifold parts are treated.
  - [x] Task 8.2. Create the SVG figure of a mesh at 100%, 50%, 10% and 1% of its triangles in
    `docs/modules/ROOT/images/`, generated from real output of the simplifier with a throwaway program outside the
    repository. Keep the file small (a mesh of about 2 000 triangles at 100%).
  - [x] Task 8.3. In `mesh-cleaning.adoc`, link the new page instead of issue #143. Link it from `meshes.adoc` too.
  - [x] Task 8.4. Add the `### Added` entry under `## [Unreleased]` in `CHANGELOG.md`.
  - [x] Task 8.5. Build the documentation (`npm run build` and `npm run validate:mermaid` in `docs/`) with no warnings and
    check `nav.adoc` (AC-DOC). Do not include the user's `docs/package-lock.json` change.

## Changes after the plan

- **Boundary error.** With only a maximum error, a hole could shrink, because the original vertices stay on the surface
  that covers it. `BoundaryErrorTracker` was added: original boundary vertices must also stay within the maximum error of
  the simplified boundary. It is tested by `BoundaryErrorTrackerTest`, `simplify_whenOpenMeshWithHole_keepsHole` and
  `simplify_whenCurvedBoundaryAndMaximumError_keepsBoundary`.
- **Review fixes.** A triangle whose three edges are on the boundary is no longer collapsed, because it can be the only
  link between parts touching at single vertices. Zero-area input triangles must stay so in a collapse. `simplify` rejects
  used vertices that are not finite and cell sizes too small for the mesh, and `cancel()` documents that it has no effect
  from `onSimplifyEnd`.
