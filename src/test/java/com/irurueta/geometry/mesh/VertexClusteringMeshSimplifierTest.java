/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.geometry.mesh;

import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link VertexClusteringMeshSimplifier}.
 */
class VertexClusteringMeshSimplifierTest {

    /**
     * Subdivision level of the icosphere with 20480 triangles.
     */
    private static final int SPHERE_LEVEL = 5;

    /**
     * Subdivision level of a small icosphere, with 1280 triangles.
     */
    private static final int SMALL_SPHERE_LEVEL = 3;

    /**
     * Cell size of the acceptance criterion.
     */
    private static final double CELL_SIZE = 0.25;

    /**
     * Maximum number of triangles of the acceptance criterion.
     */
    private static final int MAXIMUM_SPHERE_TRIANGLES = 2000;

    /**
     * Target number of triangles.
     */
    private static final int TARGET = 300;

    /**
     * Target ratio.
     */
    private static final double RATIO = 0.25;

    /**
     * Maximum error on the sphere.
     */
    private static final double MAXIMUM_ERROR = 0.05;

    /**
     * Number of quads around the cylinder.
     */
    private static final int CYLINDER_COLUMNS = 64;

    /**
     * Number of quads along the cylinder.
     */
    private static final int CYLINDER_ROWS = 20;

    /**
     * Cell size used on the cylinder. The seam lies inside a cell.
     */
    private static final double CYLINDER_CELL_SIZE = 0.3;

    /**
     * Number of quads along each side of the square with groups.
     */
    private static final int GROUP_GRID_SIZE = 16;

    /**
     * Cell size used on the square with groups. The border between groups lies inside a cell.
     */
    private static final double GROUP_CELL_SIZE = 0.2;

    /**
     * Comparison tolerance.
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * A new instance uses vertex clustering and has no cell size.
     */
    @Test
    void constructor_whenCreated_hasNoCellSize() {
        final var simplifier = new VertexClusteringMeshSimplifier();

        assertNull(simplifier.getCellSize());
        assertEquals(MeshSimplifierMethod.VERTEX_CLUSTERING, simplifier.getMethod());
    }

    /**
     * A positive cell size is kept, and can be unset.
     *
     * @throws LockedException never.
     */
    @Test
    void setCellSize_whenValid_setsValue() throws LockedException {
        final var simplifier = new VertexClusteringMeshSimplifier();

        simplifier.setCellSize(CELL_SIZE);
        assertEquals(CELL_SIZE, simplifier.getCellSize());

        simplifier.setCellSize(null);
        assertNull(simplifier.getCellSize());
    }

    /**
     * Values which are not positive and finite are rejected and the previous value is kept.
     *
     * @throws LockedException never.
     */
    @Test
    void setCellSize_whenNotPositiveAndFinite_throwsIllegalArgumentException() throws LockedException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CELL_SIZE);

        for (final var value : new double[]{0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> simplifier.setCellSize(value));
        }
        assertEquals(CELL_SIZE, simplifier.getCellSize());
    }

    /**
     * The cell size cannot be changed while running.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void setCellSize_whenRunning_throwsLockedException()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CELL_SIZE);
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier running) {
                assertThrows(LockedException.class, () -> simplifier.setCellSize(1.0));
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier running) {
                // not checked
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier running, final float progress) {
                // not checked
            }
        });

        simplifier.simplify(MeshTestData.icosphere(1));

        assertEquals(CELL_SIZE, simplifier.getCellSize());
    }

    /**
     * A cell size cannot be combined with a stop condition.
     *
     * @throws LockedException never.
     */
    @Test
    void simplify_whenCellSizeAndStopCondition_throwsIllegalArgumentException() throws LockedException {
        final var mesh = MeshTestData.icosphere(0);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CELL_SIZE);

        simplifier.setTargetTriangles(TARGET);
        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
        simplifier.setTargetTriangles(null);
        simplifier.setTargetRatio(RATIO);
        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
        simplifier.setTargetRatio(null);
        simplifier.setMaximumError(MAXIMUM_ERROR);
        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
        simplifier.setMaximumError(null);
        simplifier.setMaximumRelativeError(MAXIMUM_ERROR);
        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
    }

    /**
     * Either a cell size or a stop condition is required.
     */
    @Test
    void simplify_whenNeitherCellSizeNorStopCondition_throwsIllegalArgumentException() {
        final var mesh = MeshTestData.icosphere(0);
        final var simplifier = new VertexClusteringMeshSimplifier();

        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
    }

    /**
     * Acceptance criterion 6: the clustered sphere has few triangles, none degenerate, and stays close to the sphere.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSphereAndCellSize_reducesTriangles()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CELL_SIZE);

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        assertEquals(mesh.getNumberOfVertices(), result.originalVertices());
        assertEquals(mesh.getNumberOfTriangles(), result.originalTriangles());
        assertEquals(simplified.getNumberOfVertices(), result.vertices());
        assertEquals(simplified.getNumberOfTriangles(), result.triangles());
        assertTrue(result.triangles() > 0);
        assertTrue(result.triangles() < MAXIMUM_SPHERE_TRIANGLES);
        assertNoDegenerateTriangles(simplified);
        final var coordinates = simplified.getCoordinates();
        for (var i = 0; i < coordinates.length; i += 3) {
            final var radius = Math.sqrt(coordinates[i] * coordinates[i] + coordinates[i + 1] * coordinates[i + 1]
                    + coordinates[i + 2] * coordinates[i + 2]);
            assertEquals(1.0, radius, CELL_SIZE);
        }
        assertTrue(result.maximumDistance() > 0.0);
        assertTrue(result.maximumDistance() < CELL_SIZE);
        assertTrue(result.meanDistance() <= result.maximumDistance());
    }

    /**
     * The search by number of triangles meets the target without going needlessly below it.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetTriangles_meetsTarget() throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetTriangles(TARGET);

        final var result = simplifier.simplify(MeshTestData.icosphere(SMALL_SPHERE_LEVEL));

        assertTrue(result.triangles() <= TARGET);
        assertTrue(result.triangles() > TARGET / 2);
        assertNoDegenerateTriangles(result.mesh());
    }

    /**
     * The search by ratio meets the number of triangles given by the ratio.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetRatio_meetsRatio() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SMALL_SPHERE_LEVEL);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() <= RATIO * mesh.getNumberOfTriangles());
        assertTrue(result.triangles() > RATIO * mesh.getNumberOfTriangles() / 2);
    }

    /**
     * A target which is not below the number of triangles changes nothing.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetNotBelowInput_returnsInput()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(1);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetRatio(1.0);

        final var result = simplifier.simplify(mesh);

        assertArrayEquals(mesh.getCoordinates(), result.mesh().getCoordinates());
        assertArrayEquals(mesh.getIndices(), result.mesh().getIndices());
        assertEquals(0.0, result.maximumDistance(), TOLERANCE);
    }

    /**
     * The search by error reduces triangles without exceeding the error.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenMaximumError_neverExceedsIt() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setMaximumError(MAXIMUM_ERROR);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() > 0);
        assertTrue(result.triangles() < mesh.getNumberOfTriangles() / 4);
        assertTrue(result.maximumDistance() <= MAXIMUM_ERROR);
    }

    /**
     * When the target can be met within the error, the result is the same as without the error.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetWithinMaximumError_meetsTarget()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SMALL_SPHERE_LEVEL);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetTriangles(TARGET);
        final var expected = simplifier.simplify(mesh);
        simplifier.setMaximumError(1.0);

        final var result = simplifier.simplify(mesh);

        assertArrayEquals(expected.mesh().getCoordinates(), result.mesh().getCoordinates());
        assertArrayEquals(expected.mesh().getIndices(), result.mesh().getIndices());
    }

    /**
     * When the target cannot be met within the error, the error limit applies.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetAndMaximumError_stopsAtError()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        final var target = TARGET / 10;
        simplifier.setTargetTriangles(target);
        simplifier.setMaximumError(MAXIMUM_ERROR);

        final var result = simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL));

        assertTrue(result.triangles() > target);
        assertTrue(result.maximumDistance() <= MAXIMUM_ERROR);
    }

    /**
     * A target which no size can meet gives the coarsest mesh still having triangles.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetZero_returnsCoarsestValidMesh()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(MeshTestData.icosphere(SMALL_SPHERE_LEVEL));

        assertTrue(result.triangles() > 0);
        assertTrue(result.triangles() < TARGET / 10);
    }

    /**
     * When no size is within the error, only degenerate triangles and unused vertices are removed.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenErrorCannotBeMet_returnsCleanedInput()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = new TriangleMesh3D(new double[]{
                5, 5, 5,
                0, 0, 0,
                1, 0, 0,
                0, 1, 0,
                2, 0, 0
        }, new int[]{1, 2, 3, 1, 2, 4, 1, 1, 3});
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setMaximumError(0.0);
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(mesh);

        assertArrayEquals(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0}, result.mesh().getCoordinates());
        assertArrayEquals(new int[]{0, 1, 2}, result.mesh().getIndices());
        assertEquals(0.0, result.maximumDistance(), TOLERANCE);
    }

    /**
     * The two sides of a texture seam are never averaged.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTextureSeamOnCylinder_doesNotAverageSides()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CYLINDER_CELL_SIZE);

        final var result = simplifier.simplify(cylinder());

        final var mesh = result.mesh();
        final var coordinates = mesh.getCoordinates();
        final var textureCoordinates = mesh.getTextureCoordinates();
        var low = 0;
        var high = 0;
        for (var i = 0; i < mesh.getNumberOfVertices(); i++) {
            var angle = Math.atan2(coordinates[3 * i + 1], coordinates[3 * i]) / (2.0 * Math.PI);
            angle = angle < 0.0 ? angle + 1.0 : angle;
            final var u = textureCoordinates[2 * i];
            final var difference = Math.abs(u - angle);
            assertTrue(Math.min(difference, 1.0 - difference) < CYLINDER_CELL_SIZE / 2.0);
            if (Math.abs(coordinates[3 * i + 1]) < CYLINDER_CELL_SIZE / 2.0 && coordinates[3 * i] > 0.0) {
                if (u < 0.5) {
                    low++;
                } else {
                    high++;
                }
            }
        }
        assertTrue(low > 0);
        assertEquals(low, high);
        final var indices = mesh.getIndices();
        for (var i = 0; i < indices.length; i += 3) {
            for (var corner = 0; corner < 3; corner++) {
                assertEquals(textureCoordinates[2 * indices[i + corner]],
                        textureCoordinates[2 * indices[i + (corner + 1) % 3]], 0.5);
            }
        }
    }

    /**
     * Attributes of clustered vertices are averaged, and normals normalized or zero when they cancel out.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenAttributes_averagesThem() throws LockedException, MeshSimplifierCancelledException {
        // vertices 0 and 3 share a cell, as do vertices 1 and 4
        final var coordinates = new double[]{
                0, 0, 0,
                4, 0, 0,
                0, 4, 0,
                0.5, 0, 0,
                4.5, 0, 0
        };
        final var indices = new int[]{0, 1, 2, 3, 4, 2, 0, 3, 2};
        final var normals = new double[]{0, 0, 1, 1, 0, 0, 0, 0, 1, 0, 0, -1, 0, 1, 0};
        final var colors = new float[]{0.0f, 0.2f, 0.4f, 0.6f, 0.8f};
        final var texture = new float[]{0, 0, 1, 0, 0, 1, 1, 0, 3, 0};
        final var mesh = new TriangleMesh3D(coordinates, indices, normals, colors, 1, texture, texture);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(1.0);

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        // vertices 1 and 4 are not connected inside their cell, so they stay separate at the same position
        assertArrayEquals(new double[]{0.25, 0, 0, 4.25, 0, 0, 0, 4, 0, 4.25, 0, 0},
                simplified.getCoordinates(), TOLERANCE);
        assertArrayEquals(new int[]{0, 1, 2, 0, 3, 2}, simplified.getIndices());
        assertArrayEquals(new double[]{0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0}, simplified.getNormals(), TOLERANCE);
        assertArrayEquals(new float[]{0.3f, 0.2f, 0.4f, 0.8f}, simplified.getColors(), (float) TOLERANCE);
        assertArrayEquals(new float[]{0.5f, 0, 1, 0, 0, 1, 3, 0}, simplified.getTextureCoordinates(),
                (float) TOLERANCE);
        assertArrayEquals(simplified.getTextureCoordinates(), simplified.getTextureCoordinates2(),
                (float) TOLERANCE);
    }

    /**
     * Without texture coordinates the vertices of a cell are merged, so triangles become repeated and are removed.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTrianglesBecomeRepeated_keepsTheFirstOne()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = new TriangleMesh3D(new double[]{
                0, 0, 0,
                4, 0, 0,
                0, 4, 0,
                0.5, 0, 0,
                4.5, 0, 0
        }, new int[]{0, 1, 2, 4, 3, 2});
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(1.0);

        final var result = simplifier.simplify(mesh);

        assertArrayEquals(new double[]{0.25, 0, 0, 4.25, 0, 0, 0, 4, 0}, result.mesh().getCoordinates(),
                TOLERANCE);
        assertArrayEquals(new int[]{0, 1, 2}, result.mesh().getIndices());
        assertNull(result.mesh().getNormals());
        assertNull(result.mesh().getTextureCoordinates());
    }

    /**
     * An empty mesh gives an empty mesh, both with a cell size and when searching it.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenEmptyMesh_returnsEmptyMesh() throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(CELL_SIZE);
        final var clustered = simplifier.simplify(new TriangleMesh3D());
        simplifier.setCellSize(null);
        simplifier.setTargetTriangles(TARGET);
        final var searched = simplifier.simplify(new TriangleMesh3D());

        for (final var result : new MeshSimplificationResult[]{clustered, searched}) {
            assertEquals(0, result.vertices());
            assertEquals(0, result.triangles());
            assertEquals(0.0, result.maximumDistance(), TOLERANCE);
            assertEquals(0.0, result.meanDistance(), TOLERANCE);
        }
    }

    /**
     * A cell size for which cells cannot be numbered is rejected instead of joining unrelated vertices.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCellTooSmallForMesh_throwsIllegalArgumentException()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(1);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(Double.MIN_VALUE);

        assertThrows(IllegalArgumentException.class, () -> simplifier.simplify(mesh));
        assertFalse(simplifier.isLocked());

        simplifier.setCellSize(1e-300);
        assertEquals(mesh.getNumberOfTriangles(), simplifier.simplify(mesh).triangles());
    }

    /**
     * A cell larger than the mesh removes every triangle.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCellLargerThanMesh_returnsEmptyMesh()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(10.0);

        final var result = simplifier.simplify(MeshTestData.icosphere(1));

        assertEquals(0, result.vertices());
        assertEquals(0, result.triangles());
        assertEquals(Double.POSITIVE_INFINITY, result.maximumDistance());
    }

    /**
     * Cancelling from the listener ends both a clustering and a search.
     *
     * @throws LockedException never.
     */
    @Test
    void simplify_whenCancelledFromListener_throwsMeshSimplifierCancelledException() throws LockedException {
        final var mesh = MeshTestData.icosphere(1);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier running) {
                // not checked
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier running) {
                // not checked
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier running, final float progress) {
                running.cancel();
            }
        });

        simplifier.setCellSize(CELL_SIZE);
        assertThrows(MeshSimplifierCancelledException.class, () -> simplifier.simplify(mesh));

        simplifier.setCellSize(null);
        simplifier.setTargetRatio(RATIO);
        assertThrows(MeshSimplifierCancelledException.class, () -> simplifier.simplify(mesh));
    }

    /**
     * Every output triangle keeps the group of its input triangle, and no vertex is used by two groups.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenGroups_keepsThemWithoutSharedVertices()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.unitSquareGridWithGroups(GROUP_GRID_SIZE, GROUP_GRID_SIZE);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(GROUP_CELL_SIZE);

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        assertTrue(simplified.getNumberOfTriangles() > 0);
        assertTrue(simplified.getNumberOfTriangles() < mesh.getNumberOfTriangles());
        assertGroupsNotMixed(simplified);
        final var coordinates = simplified.getCoordinates();
        final var indices = simplified.getIndices();
        final var groups = simplified.getTriangleGroups();
        final var triangles = new int[2];
        for (var i = 0; i < indices.length; i++) {
            final var x = coordinates[3 * indices[i]];
            // cells are wide enough for the border vertices to move at most one cell away from x = 0.5
            if (groups[i / 3] == 0) {
                assertTrue(x < 0.5 + GROUP_CELL_SIZE);
            } else {
                assertTrue(x > 0.5 - GROUP_CELL_SIZE);
            }
            triangles[groups[i / 3]]++;
        }
        assertTrue(triangles[0] > 0);
        assertTrue(triangles[1] > 0);
    }

    /**
     * Groups do not move vertices, and both groups have vertices at the same positions along their border.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenGroups_sharesBorderPositions() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.unitSquareGridWithGroups(GROUP_GRID_SIZE, GROUP_GRID_SIZE);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(GROUP_CELL_SIZE);
        final var plain = simplifier.simplify(MeshTestData.unitSquareGrid(GROUP_GRID_SIZE, GROUP_GRID_SIZE));

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        // merging vertices at the same position gives the mesh obtained without groups, so there is no gap
        final var merged = TriangleMesh3D.fromTriangles(simplified.toTriangles());
        assertEquals(plain.triangles(), simplified.getNumberOfTriangles());
        assertEquals(plain.vertices(), merged.getNumberOfVertices());
        assertTrue(simplified.getNumberOfVertices() > plain.vertices());
        assertEquals(plain.maximumDistance(), result.maximumDistance(), TOLERANCE);
        assertEquals(plain.meanDistance(), result.meanDistance(), TOLERANCE);
    }

    /**
     * Extra attributes are averaged by cluster, and groups follow the kept triangles.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenExtraAttributes_averagesThem() throws LockedException, MeshSimplifierCancelledException {
        // vertices 0 and 3 share a cell, as do vertices 1 and 4
        final var mesh = new TriangleMesh3D(new double[]{
                0, 0, 0,
                4, 0, 0,
                0, 4, 0,
                0.5, 0, 0,
                4.5, 0, 0
        }, new int[]{0, 3, 2, 0, 1, 2, 4, 3, 2});
        mesh.setExtraAttributes(new float[]{0, 10, 2, 20, 4, 30, 1, 50, 4, 60}, 2);
        mesh.setTriangleGroups(new int[]{7, -3, -3});
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(1.0);

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        // the first triangle is degenerate after clustering, so only group -3 remains
        assertEquals(2, simplified.getExtraAttributeComponents());
        assertArrayEquals(new int[]{-3}, simplified.getTriangleGroups());
        assertArrayEquals(new float[]{3, 40, 0.5f, 30, 4, 30}, simplified.getExtraAttributes(), (float) TOLERANCE);
    }

    /**
     * With texture coordinates, groups are kept and vertices of different groups are not averaged.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenGroupsAndTextureCoordinates_doesNotAverageGroups()
            throws LockedException, MeshSimplifierCancelledException {
        final var grid = MeshTestData.unitSquareGridWithGroups(GROUP_GRID_SIZE, GROUP_GRID_SIZE);
        final var coordinates = grid.getCoordinates();
        final var textureCoordinates = new float[2 * grid.getNumberOfVertices()];
        for (var i = 0; i < grid.getNumberOfVertices(); i++) {
            textureCoordinates[2 * i] = (float) coordinates[3 * i];
            textureCoordinates[2 * i + 1] = (float) coordinates[3 * i + 1];
        }
        grid.setTextureCoordinates(textureCoordinates);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setCellSize(GROUP_CELL_SIZE);

        final var result = simplifier.simplify(grid);

        final var simplified = result.mesh();
        assertGroupsNotMixed(simplified);
        final var indices = simplified.getIndices();
        final var groups = simplified.getTriangleGroups();
        final var uv = simplified.getTextureCoordinates();
        for (var i = 0; i < indices.length; i++) {
            if (groups[i / 3] == 0) {
                assertTrue(uv[2 * indices[i]] <= 0.5f);
            } else {
                assertTrue(uv[2 * indices[i]] >= 0.5f);
            }
        }
    }

    /**
     * The search by ratio also meets its target with groups, and keeps them.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetRatioAndGroups_keepsGroups()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.unitSquareGridWithGroups(GROUP_GRID_SIZE, GROUP_GRID_SIZE);
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() > 0);
        assertTrue(result.triangles() <= RATIO * mesh.getNumberOfTriangles());
        assertGroupsNotMixed(result.mesh());
    }

    /**
     * When the input is the result, its degenerate triangles and their groups are removed, and vertices shared by
     * several groups are split.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenErrorCannotBeMetWithGroups_returnsCleanedSplitInput()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = new TriangleMesh3D(new double[]{
                0, 0, 0,
                1, 0, 0,
                0, 1, 0,
                1, 1, 0
        }, new int[]{0, 1, 2, 0, 0, 1, 1, 3, 2});
        mesh.setTriangleGroups(new int[]{1, 2, 3});
        final var simplifier = new VertexClusteringMeshSimplifier();
        simplifier.setMaximumError(0.0);
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(mesh);

        final var simplified = result.mesh();
        assertArrayEquals(new int[]{1, 3}, simplified.getTriangleGroups());
        assertEquals(6, simplified.getNumberOfVertices());
        assertGroupsNotMixed(simplified);
        assertEquals(0.0, result.maximumDistance(), TOLERANCE);
        assertEquals(0.0, result.meanDistance(), TOLERANCE);
    }

    /**
     * Checks that a mesh has groups and that no vertex is used by triangles of two groups.
     *
     * @param mesh mesh to check.
     */
    private static void assertGroupsNotMixed(final TriangleMesh3D mesh) {
        final var indices = mesh.getIndices();
        final var groups = mesh.getTriangleGroups();
        final var vertexGroups = new Integer[mesh.getNumberOfVertices()];
        for (var i = 0; i < indices.length; i++) {
            if (vertexGroups[indices[i]] == null) {
                vertexGroups[indices[i]] = groups[i / 3];
            }
            assertEquals(vertexGroups[indices[i]], groups[i / 3]);
        }
    }

    /**
     * Checks that every triangle of a mesh has a non-zero area.
     *
     * @param mesh mesh to check.
     */
    private static void assertNoDegenerateTriangles(final TriangleMesh3D mesh) {
        for (var i = 0; i < mesh.getNumberOfTriangles(); i++) {
            assertTrue(mesh.getTriangleArea(i) > 0.0);
        }
    }

    /**
     * Creates an open cylinder of radius 1 and height 2 around the z axis, with a texture seam at angle zero: the
     * vertices of the seam are duplicated, with horizontal texture coordinate 0 on one side and 1 on the other.
     *
     * @return the cylinder.
     */
    private static TriangleMesh3D cylinder() {
        final var vertices = (CYLINDER_COLUMNS + 1) * (CYLINDER_ROWS + 1);
        final var coordinates = new double[3 * vertices];
        final var textureCoordinates = new float[2 * vertices];
        for (var i = 0; i < vertices; i++) {
            final var column = i % (CYLINDER_COLUMNS + 1);
            final var row = i / (CYLINDER_COLUMNS + 1);
            final var angle = 2.0 * Math.PI * (column % CYLINDER_COLUMNS) / CYLINDER_COLUMNS;
            coordinates[3 * i] = Math.cos(angle);
            coordinates[3 * i + 1] = Math.sin(angle);
            coordinates[3 * i + 2] = 2.0 * row / CYLINDER_ROWS;
            textureCoordinates[2 * i] = (float) column / CYLINDER_COLUMNS;
            textureCoordinates[2 * i + 1] = (float) row / CYLINDER_ROWS;
        }
        return new TriangleMesh3D(coordinates, MeshTestData.gridIndices(CYLINDER_COLUMNS, CYLINDER_ROWS), null, null,
                0, textureCoordinates, null);
    }
}
