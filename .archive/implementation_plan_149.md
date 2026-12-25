# Implementation plan: triangle groups, extra vertex attributes and crease angle in mesh simplification (#149)

## Task summary

`irurueta-geometry-io` needs to join several chunks into one `TriangleMesh3D`, simplify it and split it again. The edge
collapse simplifier does not tell which part of the input each triangle comes from, the mesh cannot hold more attributes
than one set of colours and two of texture coordinates, and a mesh with one normal per face cannot be simplified because
every vertex becomes fixed. Goal: optional `int` groups per triangle, optional extra `float` vertex attributes, and an
optional crease angle. Without them, results stay exactly as they are.

Source: GitHub issue #149
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **Vertices are never shared between groups in the output.** An input vertex used by triangles of several groups is
  split first, in one shared package-private helper. An edge between two groups then always has different wedges at both
  ends, so it is a seam for the existing code, which already collapses both sides together.
- **Crease angle is applied to the normals before finding seams.** At each position, normals joined by a chain of angles
  not larger than the crease angle get the same averaged normal. Then the existing comparison of attributes finds the seams.
  Averaging also happens across group and texture seams, so shading stays continuous there.
- **Chains are transitive.** With 30 degrees, normals at 0, 25 and 50 degrees at one position are averaged together. The
  ticket does not define this case. The result does not depend on the order of the triangles. It is documented.
- **Averages are weighted by triangle area**, as `TriangleMesh3D.computeVertexNormals()` does.
- **`VertexClusteringMeshSimplifier` and `MeshCleaner` keep groups and extra attributes** (R7 also allows only documenting
  that they do not).
- **Groups follow the number of triangles.** `setIndices` with a different number of triangles throws
  `IllegalArgumentException` while groups are set, as mismatched attributes do. `setMesh` removes groups and extra
  attributes. Existing constructors and signatures do not change.
- **`serialVersionUID` of `TriangleMesh3D` stays `1L`:** the class has not been released yet.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). A sphere of 20 480 triangles in 5 groups, simplified with ratio 0.1, has at most 2 048 triangles. Every triangle has a group, no vertex is used by two groups, and the result has no open border once vertices at the same position are merged." | unit test `QuadricEdgeCollapseMeshSimplifierTest#simplify_whenSphereHasGroups_keepsGroupsWithoutGaps` | Task 1, Task 2, Task 5, Task 7 | text |
| 2 | "AC2 (R2). A flat square with two groups split at x = 0.5, simplified with ratio 0.1: every vertex at x = 0.5 of one group has a vertex at the same position in the other." | unit test `QuadricEdgeCollapseMeshSimplifierTest#simplify_whenSquareHasTwoGroups_keepsBorderVerticesPaired` | Task 2, Task 5, Task 7 | text |
| 3 | "AC3 (R3). A mesh with 12 extra components, each a linear function of the position on a flat square, keeps those values at the new vertices within 1e-5." | unit test `QuadricEdgeCollapseMeshSimplifierTest#simplify_whenExtraAttributes_interpolatesThem` | Task 1, Task 5, Task 7 | text |
| 4 | "AC4 (R4). A sphere of 20 000 triangles with per-face normals, ratio 0.1 and a crease angle of 30 degrees has at most 2 000 triangles. A cube with per-face normals keeps the normals of its faces." | unit tests `simplify_whenSphereHasFaceNormalsAndCreaseAngle_meetsTarget`, `simplify_whenCubeHasFaceNormalsAndCreaseAngle_keepsFaceNormals` | Task 3, Task 5, Task 7 | text |
| 5 | "AC5 (R5). The existing simplifier tests pass unchanged." | existing `QuadricEdgeCollapseMeshSimplifierTest`, `VertexClusteringMeshSimplifierTest`, `MeshSimplifierTest` and `CollapseMeshTest` methods, not edited | Task 5, Task 6, Task 7 | text |
| 6 | "AC6 (R6). Invalid values throw `IllegalArgumentException`." | unit tests in `TriangleMesh3DTest` and `QuadricEdgeCollapseMeshSimplifierTest#setCreaseAngle_whenInvalid_throwsIllegalArgumentException` | Task 1, Task 7 | text |
| 7 | "AC-DOC. The mesh and mesh simplification pages and the changelog describe groups, extra attributes and the crease angle." | `/iru-update-docs` and the Antora build | Task 8 | none |
| 8 | derived (R7): copying a mesh copies groups and extra attributes, and `MeshCleaner` and `VertexClusteringMeshSimplifier` keep them | unit tests in `TriangleMesh3DTest`, `MeshCleanerTest`, `VertexClusteringMeshSimplifierTest` | Task 1, Task 4, Task 6 | text |

## Current code state

All classes are in `src/main/java/com/irurueta/geometry/mesh/`, tests in `src/test/java/com/irurueta/geometry/mesh/`.

- **`TriangleMesh3D`**: primitive arrays, all copied in and out. `assign(...)` serves the constructors and `setMesh`;
  static `validate(...)` checks lengths; `copyFrom` copies every field, `copy()` goes through it. Attribute setters
  validate first, so a failure leaves the mesh unchanged. Nothing is stored per triangle.
- **`CollapseMesh`** (package-private): the constructor `(mesh, lockBoundary, lockSeams)` groups input vertices by position
  (local array `groups`: do not confuse it with triangle groups), drops triangles that repeat a position (`kept`, `used`),
  and numbers vertices and wedges in input vertex order. A wedge holds `stride` attributes, compared by
  `sameAttributes`. `classify` fixes vertices with more than two wedges. `mergeWedges` pairs wedges through the removed
  triangles, `flip` never flips seam edges, and `toMesh` writes live triangles in input order, one vertex per wedge.
  Triangle indices never change, so a triangle keeps its group for the whole run.
- **`EdgeCollapser`**: works on positions and seams only. **It needs no change.**
- **`QuadricEdgeCollapseMeshSimplifier`**: options with getter and setter (`checkNotRunning()`, then validation).
  `doSimplify` measures distances from the original mesh.
- **`VertexClusteringMeshSimplifier`**: the inner class `Input` reads the arrays once. `cluster` gives each used vertex a cell and
  a cluster (connected parts of the cell if `textured`, else the cell itself), positions are averaged by cell and
  attributes by cluster. `clusterTriangles` drops triangles, and `compact` removes unused vertices and builds the mesh.
- **`MeshCleaner`**: every operation ends in `build(...)`, reached from `compactVertices`, `keepTriangles` and
  `orientConsistently`. All of them would lose the new data today.
- **Fixtures** (`MeshTestData`): `icosphere(5)` has 20 480 triangles, plus `unitSquareGrid`, `subdividedCube`,
  `seamUnitSquareGrid`. `TriangleMesh3D.fromTriangles(mesh.toTriangles())` merges vertices at the same position.
- **Dependencies checked**: irurueta-algebra, -numerical, -statistics and -sorting have nothing for mesh attributes or
  grouping normals. Nothing to reuse and nothing to report.
- **Precedent**: `.archive/implementation_plan_143.md`.
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them by hand.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: no `m` prefixes, members ordered by visibility, `final var`, package-private tests named
  `method_whenCondition_expectedResult`, private helpers, every constructor documented, license header, no `volatile`.
  New classes say in their Javadoc that they are not thread-safe, unless they only have static methods.
- Never let the iteration order of a `HashMap`/`HashSet` affect a result. CPD runs at `verify`: do not copy blocks.
- Do not edit existing test methods of the simplifiers or `CollapseMeshTest` (AC5). Only add new ones.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run mesh tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"TriangleMesh3DTest\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Mesh data

Parallelizable: yes (single task)

- [x] **Task 1. Add triangle groups and extra attributes to `TriangleMesh3D`** _(java)_ — tests in TriangleMesh3DTest, fixtures in MeshTestData (TriangleMesh3D: 100% line, 99.3% branch coverage), full suite 9351 tests green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Add the fields `int[] triangleGroups`, `float[] extraAttributes` and `int extraAttributeComponents` (0 when
    there are none), and the constant `MIN_EXTRA_ATTRIBUTE_COMPONENTS = 1`. Public API:

    ```java
    public int[] getTriangleGroups()                  // copy, or null
    public boolean areTriangleGroupsAvailable()
    public void setTriangleGroups(int[] triangleGroups)        // null removes them; any int value is valid
    public float[] getExtraAttributes()               // copy, or null
    public int getExtraAttributeComponents()          // 0 when not available
    public boolean areExtraAttributesAvailable()
    public void setExtraAttributes(float[] extraAttributes, int components) // null removes them, components ignored
    ```
  - [x] Task 1.2. Validation (`IllegalArgumentException`, mesh unchanged): groups length equals the number of triangles;
    components at least 1; extra length equals `components * vertices`, computed in `long` to avoid overflow; `setIndices`
    with another number of triangles while groups are set. None of the new setters drops the cached adjacency.
  - [x] Task 1.3. `copyFrom` copies the three fields. `setMesh` (both overloads) removes them. Update the class Javadoc and
    that of `setMesh` and `setIndices`.
  - [x] Task 1.4. Add to `TriangleMesh3DTest`: values set, returned as copies and removed with `null`; each invalid length
    and component count; `setIndices` with and without the same number of triangles; `setMesh` removes them; copy,
    `copyFrom`, `copyTo` and serialization keep them and copies are independent; adjacency stays cached.
  - [x] Task 1.5. Add fixtures to `MeshTestData`, so that later tasks do not edit that file: `withFaceNormals(mesh)` (three
    own vertices per triangle, with the normal of the triangle), `uvSphere(segments, rings)` (closed and pointing outwards,
    `2 * segments * (rings - 1)` triangles, so `uvSphere(100, 101)` has 20 000), and
    `unitSquareGridWithGroups(columns, rows)` (shared vertices, group 0 for quads left of x = 0.5 and 1 for the others,
    even number of columns).

### Group 2 — Helpers and mesh cleaning

Parallelizable: yes (separate files)

- [x] **Task 2. Split vertices shared by several groups** _(java)_ — tests in TriangleGroupSplitterTest (TriangleGroupSplitter: 100% line, 100% branch coverage), full suite 9387 tests green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create `TriangleGroupSplitter.java` (package-private, final, static methods, private constructor):
    `static TriangleMesh3D split(TriangleMesh3D mesh)`. Returns the same instance when there are no groups or no vertex
    is shared by two groups. Otherwise returns a new mesh where the first group using a vertex (in triangle order) keeps
    it, and every other group gets one copy of it, with all its attributes, appended after the input vertices. Triangle
    order, corner order and groups do not change. It must be close to linear in the number of corners.
  - [x] Task 2.2. Add `static int[] vertexGroups(TriangleMesh3D splitMesh)`: group of each vertex of a mesh already split (0
    for unused vertices), or `null` without groups.
  - [x] Task 2.3. Create `TriangleGroupSplitterTest`: no groups, no shared vertices, two groups on a shared edge, three groups at one
    vertex, every attribute (extra ones included) copied, unused vertices, input unchanged.
- [x] **Task 3. Average normals within a crease angle** _(java)_ — tests in CreaseNormalsTest (CreaseNormals: 100% line, 100% branch coverage), full suite 9387 tests green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create `CreaseNormals.java` (package-private, final, static methods, private constructor):

    ```java
    // changes normals in place; positionOf[i] is the first input vertex at the position of vertex i
    static void average(double[] normals, int[] positionOf, boolean[] used, double[] weights, double creaseAngle)
    ```

    At each position, join used vertices whose normals form an angle not larger than `creaseAngle` (transitive,
    union-find). Every member gets the same bits: the normalized sum of the unit normals times their weights.
    - Angles with `atan2(|a x b|, a . b)` plus a tolerance of 1e-12: `acos` is not precise for small angles.
    - Zero and non-finite normals join nothing and do not change.
    - A set whose normals are all equal does not change, so face normals of a cube stay exact.
    - If the weighted sum cancels out (or all weights are zero) the set does not change, and its normals stay seams.
    - Compare distinct normals only, so that a vertex with many equal normals is not quadratic.
  - [x] Task 3.2. Create `CreaseNormalsTest`: below, equal to and above the angle; chain of three normals; weights; zero normals; opposite
    normals with angle PI; equal normals keep their bits; normals that are not unit length; unused vertices ignored;
    result independent of the vertex order (1e-15).
- [x] **Task 4. Keep groups and extra attributes in `MeshCleaner`** _(java)_ — tests in MeshCleanerTest (MeshCleaner: 100% line, 98.0% branch coverage), full suite 9387 tests green, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. `compactVertices` copies extra attributes as it does with colours; `keepTriangles` filters groups with
    `keep`; `build` sets both on the new mesh; `orientConsistently` keeps them as they are.
  - [x] Task 4.2. Javadoc of the class: groups and extra attributes are kept; `weld` does not compare them (like normals
    and colours), so a welded vertex can be used by several groups and has the attributes of the first vertex;
    `removeDuplicatedTriangles` keeps the group of the first triangle.
  - [x] Task 4.3. Add one new test per operation to `MeshCleanerTest`, checking groups and extra attributes, and one checking that both
    stay absent when the input has none.

### Group 3 — Simplification core

Parallelizable: yes (separate files; both use Task 2, and Task 5 also uses Task 3)

- [x] **Task 5. Support groups, extra attributes and crease angle in `CollapseMesh`** _(java)_ — tests in CollapseMeshTest (CollapseMesh: 99.2% line, 96.6% branch coverage), full suite 9402 tests green, `mvn clean install` passes with no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Add the constructor `(mesh, lockBoundary, lockSeams, Double creaseAngle)`. The current one delegates to
    it with `null`. Read the arrays from `TriangleGroupSplitter.split(mesh)`.
  - [x] Task 5.2. Extra attributes are the last values of each wedge (`stride`, `readAttributes`, `toMesh`), interpolated
    in `double` like colours. The reads and writes of the existing attributes keep their order.
  - [x] Task 5.3. Two input vertices share a wedge only if their groups are also equal. Keep the group of each kept
    triangle, and write the groups of the live ones in `toMesh`.
  - [x] Task 5.4. With normals and a crease angle, call `CreaseNormals.average` before numbering wedges. The weight of a
    vertex is the sum of the areas of the kept triangles using it.
  - [x] Task 5.5. Update the class Javadoc: wedges include the group; an edge between two groups is always a seam.
  - [x] Task 5.6. Add to `CollapseMeshTest`: seam between two groups with shared input vertices; vertex with three groups is
    fixed; seam collapse and flips never mix groups in a triangle; extra attributes interpolated; crease angle joins and
    keeps wedges; `toMesh` without collapses returns the same groups and extra attributes.
- [x] **Task 6. Support groups and extra attributes in `VertexClusteringMeshSimplifier`** _(java)_ — tests in VertexClusteringMeshSimplifierTest (VertexClusteringMeshSimplifier: 100% line, 98.2% branch coverage), full suite 9402 tests green, `mvn clean install` passes with no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. `Input` reads the split mesh, extra attributes and groups. `surfacePoints` keeps coming from the input
    mesh as given, so that splitting does not change `meanDistance`.
  - [x] Task 6.2. Clusters do not mix groups: with textures the connected parts already separate them, because groups
    share no vertices; without textures, one cluster per (cell, group), numbered by first vertex. Positions stay averaged by cell,
    so no gap appears between groups.
  - [x] Task 6.3. Extra attributes are averaged like colours. `clusterTriangles` and the cleaned mesh keep the group of
    each kept triangle, and `compact` sets both. The path without groups must give exactly the same arrays as today.
  - [x] Task 6.4. Update the class Javadoc. Add to `VertexClusteringMeshSimplifierTest`: groups kept and no vertex in two
    groups; border positions shared by both groups; extra attributes averaged; groups with texture coordinates; search
    by ratio with groups.

### Group 4 — Public option and acceptance tests

Parallelizable: yes (single task)

- [x] **Task 7. Add the crease angle to `QuadricEdgeCollapseMeshSimplifier`** _(java)_ — tests in QuadricEdgeCollapseMeshSimplifierTest (QuadricEdgeCollapseMeshSimplifier: 100% line, 100% branch coverage), mesh package 443 tests and full suite 9411 tests green, `mvn clean install` passes with no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. `Double getCreaseAngle()` and `void setCreaseAngle(Double creaseAngle) throws LockedException`: `null` by
    default (normals are compared exactly); otherwise between 0 and PI in radians, `IllegalArgumentException` for other values and `NaN`,
    keeping the previous one. Pass it to `CollapseMesh` in `doSimplify`.
  - [x] Task 7.2. Class Javadoc: groups, extra attributes, crease angle and its chains; vertices where three or more groups
    meet are fixed; groups scattered at random over the triangles leave few edges to collapse; a small group can disappear.
  - [x] Task 7.3. Add the tests of AC1 to AC4 with the names in the coverage table. AC1: `icosphere(5)` with group
    `t * 5 / triangles`; check group values, one group per vertex, and that
    `TriangleMesh3D.fromTriangles(result.toTriangles())` is closed. AC2: 100x100 quads. AC3: 12 linear functions, ratio 0.1. AC4: `withFaceNormals(uvSphere(100, 101))`,
    also checking unit normals; `withFaceNormals(subdividedCube(10))`, where each vertex normal equals that of its
    triangles (1e-12) and which is closed by position.
  - [x] Task 7.4. Add tests for the setter (default, valid limits, invalid values, `LockedException` while running) and for
    the sphere of AC4 without a crease angle, which stays with 20 000 triangles.
  - [x] Task 7.5. Run all the tests of the package `com.irurueta.geometry.mesh`, then `mvn clean install` with every quality
    gate, through `iru-gate-runner`. Restore `build-info.properties` afterwards.

### Group 5 — Documentation

Parallelizable: yes (single task)

- [x] **Task 8. Document groups, extra attributes and the crease angle** (AC-DOC) — meshes, mesh-simplification, mesh-cleaning, whats-new and CHANGELOG.md updated; Antora build with no warnings or errors, 37 Mermaid diagrams render; no source or tests touched.
  - [x] Task 8.1. `docs/modules/ROOT/pages/meshes.adoc`: rows in the data model table, availability methods, validation
    (including `setIndices` and `setMesh`), class diagram and a short example of both setters.
  - [x] Task 8.2. `docs/modules/ROOT/pages/mesh-simplification.adoc`: `setCreaseAngle` in the options table; an example that
    joins parts, simplifies and reads the groups; an example for per-face normals; groups and crease angle in the seams section;
    vertex clustering behaviour; limitations (three or more groups, scattered groups, chains of angles, small groups).
  - [x] Task 8.3. `docs/modules/ROOT/pages/mesh-cleaning.adoc`: what each operation does with groups and extra attributes.
  - [x] Task 8.4. `docs/modules/ROOT/pages/whats-new.adoc` (Unreleased) and `CHANGELOG.md` (`[Unreleased]`, Added): one
    entry for #149.
  - [x] Task 8.5. Run `/iru-update-docs` and build the Antora site without warnings. Leave `docs/package-lock.json` as it is.
