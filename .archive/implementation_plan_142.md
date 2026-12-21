# Implementation plan: mesh cleaning operations (#142)

## Task summary

Meshes from 3D reconstructions, the surface triangulators and file loaders contain duplicated vertices, zero-area and
duplicated triangles, unused vertices, small floating fragments and inconsistent winding. Simplification (#143) needs a
clean, mostly manifold input. Goal: add `com.irurueta.geometry.mesh.MeshCleaner` with six cleaning operations on the
`TriangleMesh3D` of #141 (weld, remove degenerate triangles, remove duplicated triangles, remove unreferenced vertices,
remove small components, orient consistently). Each operation returns a new mesh and counts, and leaves the input
unchanged.

Source: GitHub issue #142
Base branch: develop
Evidence: text; target: pr

Choices made with the user:
- **Results are a record.** `MeshCleaner` is a final utility class with static methods; each returns
  `MeshCleaningResult(TriangleMesh3D mesh, int removedVertices, int removedTriangles, int changedTriangles)`. It is
  stateless, so it needs no thread-safety caveat beyond the mesh's own.
- **Triangle-removal operations only remove triangles.** `removeDegenerateTriangles`, `removeDuplicatedTriangles` and
  `removeSmallComponents` never touch the vertex arrays; vertices left unused are removed by an explicit final call to
  `removeUnreferencedVertices` (the documented workflow ends with it).

Choices made on the user's behalf (challenge them in review):
- **Weld is greedy, like `TriangleMesh3D.fromTriangles`.** Vertices are visited in index order; each unassigned vertex
  starts a cluster and takes every later unassigned vertex within `tolerance` (Euclidean) that is also texture
  compatible with it. The kept vertex is the first of its cluster, with its coordinates and all its attributes (no
  averaging). Clusters are numbered in order of their first vertex, so the result keeps the relative vertex order.
- **Texture compatibility** compares both texture coordinate sets that are present, per component, with
  `|delta| <= textureTolerance` (default `MeshCleaner.DEFAULT_TEXTURE_TOLERANCE = 1e-6`). Normals and colours are not
  compared. `mergeAcrossTextureSeams = true` ignores texture coordinates.
- **Weld keeps collapsed triangles** (as `fromTriangles` does): it removes no triangle. Its `changedTriangles` is the
  number of triangles that became degenerate (repeat an index) because of the weld, so callers know whether to run
  `removeDegenerateTriangles` next.
- **Degenerate means** a repeated index or an area `<= areaThreshold` (default 0). `<=` is used so that the default
  removes exactly-zero areas: `TriangleMesh3D` already rounds collinear cross products to exactly zero.
- **Duplicated means** the same three vertex indices in any order, so a triangle and its flipped copy are duplicates.
  The first occurrence is kept. Duplicates in position (different indices at the same coordinates) are a weld matter.
- **Small components** are the edge-connected components of `TriangleMesh3D.getTriangleComponents()`. A component is
  removed when it has fewer than `minTriangles` triangles **or** its area is below `minAreaFraction` times the total
  area. Triangles of component `-1` (repeated index) belong to no component and are kept.
- **Orientation** walks each component across edges shared by exactly two triangles (breadth first from the
  lowest-index triangle) and flips a neighbour when it traverses the shared edge in the same direction. Edges with
  three or more triangles are not crossed. If the walk meets a contradiction (non-orientable part, such as a Möbius
  strip) the triangles already decided keep their state and the contradiction is ignored. Then, per component:
  - closed (every edge of the component has exactly two triangles): if its signed volume is negative, every triangle
    of the component is flipped, so the result points outwards;
  - open: if more than half of its triangles would be flipped, the opposite choice is taken, so the majority winding is
    kept and the fewest triangles change.
  A flip swaps the second and third index. `changedTriangles` counts flipped triangles. Stored vertex normals are not
  modified (documented). Degenerate triangles (component `-1`) are untouched.
- **New public helpers on `TriangleMesh3D`** (additive, no API break): `getTriangleArea(int)` and `getSignedVolume()`.
  The cleaner needs per-triangle areas, and AC6 and the orientation of closed components need the signed volume.
- **Test names follow Checkstyle** (`method_whenCondition_expectedResult`); the test names of the ticket are mapped in
  the coverage table, as in #141.
- **Parameter validation (R8):** tolerances, `areaThreshold` and `textureTolerance` must be `>= 0` and not NaN;
  `minTriangles >= 0`; `minAreaFraction` between 0 and 1 and not NaN. Otherwise `IllegalArgumentException` is thrown.
  A `null` mesh throws `NullPointerException`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). A unit cube stored as 36 unshared vertices and 12 triangles, welded with tolerance 1e-9, has 8 vertices and 12 triangles and reports 28 merged vertices. The same cube with different texture coordinates on each face keeps 24 vertices by default and 8 with the option to ignore texture coordinates" (ticket test `MeshCleanerTest#weld`) | unit tests `weld_whenUnitCubeWithUnsharedVertices_returns8VerticesAnd12Triangles`, `weld_whenFacesHaveDifferentTextureCoordinates_keeps24Vertices`, `weld_whenMergingAcrossTextureSeams_returns8Vertices` | Task 3.2, Task 3.8 | text |
| 2 | "AC2 (R2). A mesh with 12 valid triangles plus 1 triangle with indices (0, 0, 1) and 1 triangle with three collinear vertices ends with 12 triangles and reports 2 removed" (ticket test `MeshCleanerTest#removeDegenerateTriangles`) | unit test `removeDegenerateTriangles_whenRepeatedIndexAndCollinearTriangles_removes2` | Task 1, Task 3.3, Task 3.8 | text |
| 3 | "AC3 (R3). A mesh with triangle (0, 1, 2) and triangle (2, 0, 1) keeps 1 of them" (ticket test `MeshCleanerTest#removeDuplicatedTriangles`) | unit tests `removeDuplicatedTriangles_whenRotatedCopy_keepsFirst`, `removeDuplicatedTriangles_whenFlippedCopy_keepsFirst` | Task 3.4, Task 3.8 | text |
| 4 | "AC4 (R4). A unit cube with 3 extra vertices not used by any triangle ends with 8 vertices, and normals and colours still match their vertices" (ticket test `MeshCleanerTest#removeUnreferencedVertices`) | unit test `removeUnreferencedVertices_whenCubeHas3ExtraVertices_returns8VerticesWithMatchingAttributes` | Task 3.5, Task 3.8 | text |
| 5 | "AC5 (R5). A mesh made of a cube (12 triangles) and a separate single triangle keeps only the cube with a minimum of 2 triangles per component, and keeps both with a minimum of 1" (ticket test `MeshCleanerTest#removeSmallComponents`) | unit tests `removeSmallComponents_whenMinimum2_keepsOnlyCube`, `removeSmallComponents_whenMinimum1_keepsBoth`, plus an area-fraction test | Task 3.6, Task 3.8 | text |
| 6 | "AC6 (R6). A unit cube with 5 of its 12 triangles flipped ends with all computed triangle normals pointing away from the centre and signed volume 1 (tolerance 1e-12)" (ticket test `MeshCleanerTest#orientConsistently`) | unit tests `orientConsistently_whenCubeHas5FlippedTriangles_pointsOutwards`, `orientConsistently_whenCubeIsInsideOut_flipsAll`, `getSignedVolume_whenUnitCube_returns1` | Task 1, Task 3.7, Task 3.8 | text |
| 7 | "AC7 (R7). After each operation the input mesh has the same arrays as before the call" (ticket test `MeshCleanerTest#inputIsNotModified`) | unit test per operation `<operation>_whenCalled_leavesInputUnchanged` (arrays compared with `assertArrayEquals` against copies taken before the call) | Task 2, Task 3.8 | text |
| 8 | "AC8 (R8). Tolerance -1, minimum triangle count -1 and area fraction 1.5 each throw `IllegalArgumentException`" (ticket test `MeshCleanerTest#invalidParametersAreRejected`) | unit tests `weld_whenToleranceIsNegative_throwsIllegalArgumentException`, `removeSmallComponents_whenMinTrianglesIsNegative_throwsIllegalArgumentException`, `removeSmallComponents_whenAreaFractionIsGreaterThan1_throwsIllegalArgumentException`, plus NaN and the other thresholds | Task 3.8 | text |
| 9 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `mesh-cleaning.adoc` (new, added to `nav.adoc`), `whats-new.adoc` (update); content: api (one example per operation), workflow (recommended order of the operations before simplifying), figures (before and after of weld, small components and orientation); formats: Mermaid for diagrams, SVG for figures. Verification: automated-test — the documentation build reports no warnings and the new page is in `nav.adoc`." | `/iru-update-docs`, then `npm run build` and `npm run validate:mermaid` in `docs/` with no warnings | Task 4 | none |

## Current code state

- **`TriangleMesh3D`** (`src/main/java/com/irurueta/geometry/mesh/TriangleMesh3D.java`):
  - Arrays: `coordinates`, `indices`, optional `normals` (`double[]`), `colors` (`float[]`, plus `colorComponents`),
    `textureCoordinates` and `textureCoordinates2` (`float[]`).
  - Getters return copies; `areXxxAvailable()` tells whether an attribute exists. The 7-argument constructor
    `TriangleMesh3D(coordinates, indices, normals, colors, colorComponents, textureCoordinates, textureCoordinates2)`
    validates and copies (`colorComponents` is ignored when colours are `null`).
  - Measurements: `getArea()`, `triangleNormal(int, double[])`, `getTriangleNormals()`. The private
    `cross(int, double[])` returns exactly zero for triangles collinear up to rounding, so their area is 0.
  - Adjacency (lazy, cached, edge table in package-private `TriangleMeshAdjacency`):
    `getEdgeTriangles(v1, v2)`, `getTriangleComponents()` (`-1` for repeated-index triangles; components numbered in
    order of first triangle), `getNumberOfConnectedComponents()`, `isManifold()`, `isClosed()`.
  - The private `mergeWithTolerance` shows the greedy weld pattern with `KDTree3D.locateNear(pt, r, int[] list, nmax)`
    and its retry loop when the result equals `nmax`. `KDTree3D` throws `IllegalArgumentException` for fewer than 3
    points, so the weld needs a fallback (brute force) for 1 or 2 vertices.
- **Test fixtures:** `src/test/java/com/irurueta/geometry/mesh/MeshTestData.java` has `cubeCoordinates()` /
  `cubeIndices()` (8 vertices, 12 outward triangles), grid, two-cubes and shared-edge fixtures.
  `com.irurueta.geometry.SerializationHelper` exists for serialization tests.
- **Dependencies:** no irurueta dependency has mesh cleaning, union-find or orientation code. The cleaner reuses
  `KDTree3D` (this library) and the adjacency of `TriangleMesh3D`.
- **Docs:** `docs/` (Antora, module ROOT, Mermaid extension, MathJax). `nav.adoc` lists `meshes.adoc` under
  "Geometric entities". `whats-new.adoc` and `CHANGELOG.md` have an Unreleased section. Figures are SVG files in
  `docs/modules/ROOT/images/`.
- **Working tree:** `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not
  revert, commit or edit them by hand.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: no `m` prefixes, members ordered by visibility (public, protected, package-private, private),
  `final var`, test names `methodBeingTested_whenCondition_expectedResult`, package-private tests, private helpers, no
  `volatile`, every constructor documented, license header (`Copyright (C) 2026 Alberto Irurueta Carro`).
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run tests for MeshCleanerTest", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"MeshCleanerTest\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Building blocks

Parallelizable: yes (Task 1 edits `TriangleMesh3D.java` and `TriangleMesh3DTest.java`; Task 2 only creates new files)

- [x] **Task 1. Add `getTriangleArea(int)` and `getSignedVolume()` to `TriangleMesh3D`** _(java)_ — TriangleMesh3D.java, TriangleMesh3DTest.java (100% line, 99.2% branch coverage; no new quality issues)
  - [x] Task 1.1. In `TriangleMesh3D.java`, after `getArea()`:

    ```java
    /** Area of one triangle; 0 for degenerate triangles. @throws IllegalArgumentException if out of range. */
    public double getTriangleArea(final int triangle)
    /** Signed volume enclosed by the mesh, sum of a · (b × c) / 6 over the triangles. Positive when a closed mesh
        points outwards; meaningless for open meshes (documented). Repeated-index triangles add 0. */
    public double getSignedVolume()
    ```

    `getTriangleArea` reuses `checkTriangle` and the private `cross`; `getArea()` may be rewritten to sum it. The
    signed volume uses the vertex coordinates directly (`a · (b × c)`), not the rounded `cross`.
  - [x] Task 1.2. Tests in `TriangleMesh3DTest`: `getTriangleArea_whenUnitCube_returnsHalf`,
    `getTriangleArea_whenCollinear_returnsZero`, `getTriangleArea_whenIndexOutOfRange_throwsIllegalArgumentException`,
    `getSignedVolume_whenUnitCube_returns1`, `getSignedVolume_whenCubeIsInsideOut_returnsMinus1`,
    `getSignedVolume_whenEmpty_returnsZero`.
  - [x] Task 1.3. Update the class Javadoc list of measurements if it has one. (no measurements list in the class Javadoc; nothing to update)

- [x] **Task 2. Add `MeshCleaningResult`** _(java)_ — MeshCleaningResult.java, MeshCleaningResultTest.java (100% line and branch coverage; no new quality issues)
  - [x] Task 2.1. Create `src/main/java/com/irurueta/geometry/mesh/MeshCleaningResult.java`: — MeshCleaningResult.java

    ```java
    /**
     * Result of a mesh cleaning operation ...
     * @param mesh             new cleaned mesh (the input mesh is never modified).
     * @param removedVertices  number of vertices removed (merged by weld, or unreferenced).
     * @param removedTriangles number of triangles removed.
     * @param changedTriangles number of triangles changed but kept (flipped by orientation, collapsed by weld).
     */
    public record MeshCleaningResult(TriangleMesh3D mesh, int removedVertices, int removedTriangles,
                                     int changedTriangles) { }
    ```

    Compact constructor: `Objects.requireNonNull(mesh)`; negative counts throw `IllegalArgumentException`.
  - [x] Task 2.2. Create `MeshCleaningResultTest` (accessors, `null` mesh, negative counts). — MeshCleaningResultTest.java

### Group 2 — Cleaning operations

Parallelizable: yes (single task; its sub-tasks share `MeshCleaner.java` and `MeshCleanerTest.java`, so implement them
in order)

- [x] **Task 3. Add `MeshCleaner`** _(java)_ — MeshCleaner.java, MeshCleanerTest (42 tests); MeshCleaner 100% line / 98% branch coverage; full `mvn verify` (Checkstyle main+test, PMD, CPD, SpotBugs, Javadoc) clean.
  - [x] Task 3.1. Create `src/main/java/com/irurueta/geometry/mesh/MeshCleaner.java`: `public final class MeshCleaner`
    with a documented private constructor, constant `DEFAULT_TEXTURE_TOLERANCE = 1e-6`, class Javadoc describing the
    operations, the recommended order (weld → remove degenerate → remove duplicated → remove small components → orient
    → remove unreferenced vertices) and the link to the future docs page
    (`https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/mesh-cleaning.html`). Every
    operation builds the output through the 7-argument `TriangleMesh3D` constructor, keeping every attribute that is
    present. Shared private helpers:
    - `compactVertices(mesh, int[] oldToNew, int newCount)`: builds coordinates and all attribute arrays of the kept
      vertices and remaps indices (used by weld and `removeUnreferencedVertices`);
    - `keepTriangles(mesh, boolean[] keep)`: copies only the kept triangles, vertex arrays unchanged;
    - parameter checks (`checkNonNegative(double, String)`, ...).
  - [x] Task 3.2. Weld (R1):

    ```java
    public static MeshCleaningResult weld(TriangleMesh3D mesh, double tolerance)
    public static MeshCleaningResult weld(TriangleMesh3D mesh, double tolerance, double textureTolerance,
                                          boolean mergeAcrossTextureSeams)
    ```

    Greedy clustering as described in the Task summary. Neighbour search with `KDTree3D.locateNear` and the retry
    loop of `TriangleMesh3D.mergeWithTolerance` (3 or more vertices); brute force for 1 or 2 vertices; empty mesh
    returns an empty copy. Tolerance 0 merges only equal coordinates (`locateNear` with radius 0 or an exact hash, the
    implementer's choice, tested). `removedVertices = old - new`, `removedTriangles = 0`,
    `changedTriangles` = triangles that repeat an index after the weld but did not before.
  - [x] Task 3.3. `removeDegenerateTriangles(mesh)` and `removeDegenerateTriangles(mesh, double areaThreshold)` (R2):
    removes triangles that repeat an index or have `getTriangleArea(t) <= areaThreshold`.
  - [x] Task 3.4. `removeDuplicatedTriangles(mesh)` (R3): key = sorted triple (for example a record or a `long` pair),
    `HashSet`, first occurrence kept.
  - [x] Task 3.5. `removeUnreferencedVertices(mesh)` (R4): marks vertices used by any triangle (repeated-index triangles
    included), compacts with `compactVertices`.
  - [x] Task 3.6. Small components (R5):

    ```java
    public static MeshCleaningResult removeSmallComponents(TriangleMesh3D mesh, int minTriangles)
    public static MeshCleaningResult removeSmallComponents(TriangleMesh3D mesh, int minTriangles,
                                                           double minAreaFraction)
    ```

    Uses `mesh.getTriangleComponents()`, counts triangles and sums `getTriangleArea` per component; removes components
    with `count < minTriangles || area < minAreaFraction * totalArea`; keeps component `-1` triangles. The first
    overload uses fraction 0.
  - [x] Task 3.7. `orientConsistently(mesh)` (R6): breadth-first walk per component over edges with exactly two
    triangles (found with `mesh.getEdgeTriangles(a, b)`), flip flags propagated by comparing the direction of the
    shared edge in both triangles; then the closed/open rule of the Task summary, with the per-component signed volume
    computed after the tentative flips. Output: indices with the second and third index swapped for flipped
    triangles. `changedTriangles` = flipped count.
  - [x] Task 3.8. Create `src/test/java/com/irurueta/geometry/mesh/MeshCleanerTest.java` with the tests named in the
    coverage table, plus:
    - fixtures built from `MeshTestData` (36-vertex unshared cube with and without per-face texture coordinates;
      cube with 5 flipped triangles; cube plus a separate triangle; cube plus 3 extra vertices with normals and RGB
      colours);
    - weld: tolerance 0, a vertex within and outside tolerance, 1 and 2 vertices (no k-d tree), empty mesh, collapsed
      triangles counted in `changedTriangles`, attributes of the first vertex kept, second texture set compared;
    - degenerate: custom area threshold; duplicated: no duplicates returns 0;
    - small components: area fraction removes the small one, zero total area keeps everything, component `-1` kept;
    - orientation: inside-out cube flips 12, consistent cube flips 0, open grid with one flipped triangle flips 1,
      two cubes oriented independently, shared-edge (non-manifold) mesh does not throw;
    - every operation leaves its input unchanged (AC7); every invalid parameter, including NaN, throws (AC8);
      `null` mesh throws `NullPointerException`.
  - [x] Task 3.9. Update `src/main/java/com/irurueta/geometry/mesh/package-info.java` to mention `MeshCleaner` and
    `MeshCleaningResult`.

### Group 3 — Documentation

Parallelizable: yes (single task)

- [x] **Task 4. Document mesh cleaning**
  - [x] Task 4.1. Run `/iru-update-docs` with target `antora`, pages `mesh-cleaning.adoc` (new, added to `nav.adoc` right
    after `meshes.adoc` under "Geometric entities") and `whats-new.adoc` (Unreleased entry linking #142), content: api
    (one Java example per operation), workflow (Mermaid flowchart of the recommended order before simplifying, #143),
    figures (SVG before/after of weld, small components and orientation in `docs/modules/ROOT/images/`). Add a link to
    the new page from `meshes.adoc`.
  - [x] Task 4.2. Add the `### Added` entry for `MeshCleaner` (and the two new `TriangleMesh3D` methods) under
    `## [Unreleased]` in `CHANGELOG.md`.
  - [x] Task 4.3. Build the docs (`npm run build` and `npm run validate:mermaid` in `docs/`) with no warnings, and check
    that `nav.adoc` lists `mesh-cleaning.adoc` (AC-DOC). Do not commit the user's `docs/package-lock.json` change.
