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
import org.junit.jupiter.api.Timeout;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link QuadricEdgeCollapseMeshSimplifier}.
 */
class QuadricEdgeCollapseMeshSimplifierTest {

    /**
     * Subdivision level of the icosphere with 20480 triangles.
     */
    private static final int SPHERE_LEVEL = 5;

    /**
     * Subdivision level of a small icosphere, with 1280 triangles.
     */
    private static final int SMALL_SPHERE_LEVEL = 3;

    /**
     * Quads per side of the flat square of the acceptance criteria.
     */
    private static final int SQUARE_QUADS = 100;

    /**
     * Quads per edge of the cube.
     */
    private static final int CUBE_QUADS = 10;

    /**
     * Maximum error of flat meshes.
     */
    private static final double FLAT_ERROR = 1e-9;

    /**
     * Maximum error on the sphere.
     */
    private static final double SPHERE_ERROR = 0.001;

    /**
     * Comparison tolerance of attributes and positions.
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * Abscissa of the texture seam.
     */
    private static final double SEAM = 0.5;

    /**
     * Target ratio of the acceptance criteria.
     */
    private static final double RATIO = 0.1;

    /**
     * Number of triangle groups of the sphere.
     */
    private static final int SPHERE_GROUPS = 5;

    /**
     * Number of extra attribute components.
     */
    private static final int EXTRA_COMPONENTS = 12;

    /**
     * Maximum error of extra attributes.
     */
    private static final double EXTRA_TOLERANCE = 1e-5;

    /**
     * Crease angle of the acceptance criteria (30 degrees).
     */
    private static final double CREASE_ANGLE = Math.PI / 6.0;

    /**
     * Segments of the sphere with 20000 triangles.
     */
    private static final int UV_SEGMENTS = 100;

    /**
     * Rings of the sphere with 20000 triangles.
     */
    private static final int UV_RINGS = 101;

    /**
     * Comparison tolerance of normals.
     */
    private static final double NORMAL_TOLERANCE = 1e-12;

    /**
     * A new instance has the default options.
     */
    @Test
    void constructor_whenCreated_hasDefaultOptions() {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();

        assertEquals(MeshSimplifierMethod.QUADRIC_EDGE_COLLAPSE, simplifier.getMethod());
        assertFalse(simplifier.isBoundaryLocked());
        assertEquals(QuadricEdgeCollapseMeshSimplifier.DEFAULT_BOUNDARY_WEIGHT, simplifier.getBoundaryWeight());
        assertFalse(simplifier.isSeamsLocked());
        assertEquals(Math.PI / 3.0, simplifier.getMaximumNormalDeviation());
    }

    /**
     * Valid option values are kept.
     *
     * @throws LockedException never.
     */
    @Test
    void setOptions_whenValid_setsValues() throws LockedException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();

        simplifier.setBoundaryLocked(true);
        simplifier.setBoundaryWeight(0.0);
        simplifier.setSeamsLocked(true);
        simplifier.setMaximumNormalDeviation(Math.PI);

        assertTrue(simplifier.isBoundaryLocked());
        assertEquals(0.0, simplifier.getBoundaryWeight());
        assertTrue(simplifier.isSeamsLocked());
        assertEquals(Math.PI, simplifier.getMaximumNormalDeviation());
    }

    /**
     * Invalid option values are rejected and the previous ones are kept.
     */
    @Test
    void setOptions_whenInvalid_throwsIllegalArgumentException() {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();

        for (final var value : new double[]{-1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> simplifier.setBoundaryWeight(value));
        }
        for (final var value : new double[]{-0.1, 3.2, Double.NaN}) {
            assertThrows(IllegalArgumentException.class, () -> simplifier.setMaximumNormalDeviation(value));
        }
        assertEquals(QuadricEdgeCollapseMeshSimplifier.DEFAULT_BOUNDARY_WEIGHT, simplifier.getBoundaryWeight());
        assertEquals(QuadricEdgeCollapseMeshSimplifier.DEFAULT_MAXIMUM_NORMAL_DEVIATION,
                simplifier.getMaximumNormalDeviation());
    }

    /**
     * Options cannot be changed while running, and the run can be cancelled from the listener.
     *
     * @throws LockedException never.
     */
    @Test
    void simplify_whenOptionsChangedAndCancelledFromListener_throwsExceptions() throws LockedException {
        final var mesh = MeshTestData.icosphere(SMALL_SPHERE_LEVEL);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(0);
        final var progress = new ArrayList<Float>();
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier running) {
                assertThrows(LockedException.class, () -> simplifier.setBoundaryLocked(true));
                assertThrows(LockedException.class, () -> simplifier.setBoundaryWeight(1.0));
                assertThrows(LockedException.class, () -> simplifier.setSeamsLocked(true));
                assertThrows(LockedException.class, () -> simplifier.setMaximumNormalDeviation(1.0));
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier running) {
                // never reached
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier running, final float value) {
                progress.add(value);
                running.cancel();
            }
        });

        assertThrows(MeshSimplifierCancelledException.class, () -> simplifier.simplify(mesh));

        assertEquals(1, progress.size());
        assertTrue(progress.get(0) < 1.0f);
        assertFalse(simplifier.isLocked());
    }

    /**
     * Acceptance criterion 1: a sphere keeps its shape when simplified to a tenth of its triangles.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSphereAndRatio_keepsShape() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(0.1);

        final var result = simplifier.simplify(mesh);

        assertEquals(20480, result.originalTriangles());
        assertEquals(mesh.getNumberOfVertices(), result.originalVertices());
        assertTrue(result.triangles() <= 2048);
        assertEquals(result.mesh().getNumberOfTriangles(), result.triangles());
        assertEquals(result.mesh().getNumberOfVertices(), result.vertices());
        final var coordinates = result.mesh().getCoordinates();
        for (var i = 0; i < coordinates.length; i += 3) {
            final var radius = Math.hypot(Math.hypot(coordinates[i], coordinates[i + 1]), coordinates[i + 2]);
            assertTrue(radius >= 0.99 && radius <= 1.01);
        }
        assertTrue(result.maximumDistance() <= 0.01);
        assertTrue(result.meanDistance() > 0.0 && result.meanDistance() <= result.maximumDistance());
    }

    /**
     * Acceptance criterion 2: the maximum error is never exceeded.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenMaximumErrorOnly_neverExceedsIt() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(SPHERE_ERROR);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() < result.originalTriangles());
        assertTrue(result.maximumDistance() <= SPHERE_ERROR);
        assertTrue(result.mesh().isClosed());
    }

    /**
     * Acceptance criterion 2: with a target and a maximum error, the error limit is reached first.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetAndMaximumError_stopsAtError()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(100);
        simplifier.setMaximumError(SPHERE_ERROR);

        final var result = simplifier.simplify(MeshTestData.icosphere(SPHERE_LEVEL));

        assertTrue(result.triangles() > 100);
        assertTrue(result.maximumDistance() <= SPHERE_ERROR);
    }

    /**
     * Acceptance criterion 3: a flat square with a locked boundary loses all its interior vertices.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenFlatSquareAndLockedBoundary_removesInteriorVertices()
            throws LockedException, MeshSimplifierCancelledException {
        assertLockedSquare(MeshTestData.unitSquareGrid(SQUARE_QUADS, SQUARE_QUADS), SQUARE_QUADS, SQUARE_QUADS,
                FLAT_ERROR);
    }

    /**
     * Flat squares of other sizes lose all their interior vertices too.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenOtherFlatSquaresAndLockedBoundary_removesInteriorVertices()
            throws LockedException, MeshSimplifierCancelledException {
        for (final var size : new int[][]{{50, 50}, {37, 20}, {13, 90}, {150, 60}}) {
            assertLockedSquare(MeshTestData.unitSquareGrid(size[0], size[1]), size[0], size[1], FLAT_ERROR);
        }
    }

    /**
     * Acceptance criterion 3: with a penalized boundary a flat square becomes two triangles.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenFlatSquareAndPenalizedBoundary_returnsTwoTriangles()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(2);

        final var result = simplifier.simplify(MeshTestData.unitSquareGrid(SQUARE_QUADS, SQUARE_QUADS));

        assertEquals(2, result.triangles());
        assertEquals(1.0, result.mesh().getArea(), TOLERANCE);
    }

    /**
     * Acceptance criterion 4: a subdivided cube stays closed, manifold and oriented.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSubdividedCube_staysClosedAndOriented()
            throws LockedException, MeshSimplifierCancelledException {
        assertCube(MeshTestData.subdividedCube(CUBE_QUADS), new double[]{0.5, 0.5, 0.5}, FLAT_ERROR);
    }

    /**
     * Rotated and translated meshes behave like the axis aligned ones.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenRotatedAndTranslated_meetsSameResults()
            throws LockedException, MeshSimplifierCancelledException {
        for (final var offset : new double[]{0.0, 1e3}) {
            for (final var angle : new double[]{0.3, 1.1}) {
                final var tolerance = FLAT_ERROR * (1.0 + offset);
                final var square = move(MeshTestData.unitSquareGrid(SQUARE_QUADS, SQUARE_QUADS), angle, offset);
                assertLockedSquare(square, SQUARE_QUADS, SQUARE_QUADS, tolerance);

                final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
                simplifier.setTargetTriangles(2);
                final var result = simplifier.simplify(square);
                assertEquals(2, result.triangles());
                assertEquals(1.0, result.mesh().getArea(), TOLERANCE);

                final var center = move(new TriangleMesh3D(new double[]{0.5, 0.5, 0.5}, new int[0]), angle, offset)
                        .getCoordinates();
                assertCube(move(MeshTestData.subdividedCube(CUBE_QUADS), angle, offset), center, tolerance);
            }
        }
    }

    /**
     * Acceptance criterion 5: attributes stay consistent with positions.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenFlatSquareWithAttributes_keepsThemConsistent()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(200);

        final var result = simplifier.simplify(
                MeshTestData.unitSquareGridWithAttributes(SQUARE_QUADS, SQUARE_QUADS)).mesh();

        assertTrue(result.getNumberOfTriangles() <= 200);
        final var coordinates = result.getCoordinates();
        final var colors = result.getColors();
        final var textureCoordinates = result.getTextureCoordinates();
        for (var v = 0; v < result.getNumberOfVertices(); v++) {
            assertEquals(coordinates[3 * v], textureCoordinates[2 * v], TOLERANCE);
            assertEquals(coordinates[3 * v + 1], textureCoordinates[2 * v + 1], TOLERANCE);
            assertEquals(coordinates[3 * v], colors[3 * v], TOLERANCE);
            assertEquals(coordinates[3 * v + 1], colors[3 * v + 1], TOLERANCE);
            assertEquals(0.0, colors[3 * v + 2], TOLERANCE);
        }
    }

    /**
     * Acceptance criterion 5: a texture seam is still a line of edges at the same abscissa.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTextureSeam_keepsSeamLine() throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(200);

        final var result = simplifier.simplify(
                MeshTestData.seamUnitSquareGrid(SQUARE_QUADS, SQUARE_QUADS)).mesh();

        assertTrue(result.getNumberOfTriangles() <= 200);
        assertEquals(1.0, result.getArea(), TOLERANCE);
        final var coordinates = result.getCoordinates();
        final var textureCoordinates = result.getTextureCoordinates();
        final var indices = result.getIndices();
        var seamLength = 0.0;
        for (var t = 0; t < indices.length; t += 3) {
            var centroid = 0.0;
            for (var k = 0; k < 3; k++) {
                centroid += coordinates[3 * indices[t + k]] / 3.0;
            }
            final var shift = centroid > SEAM ? 1.0 : 0.0;
            for (var k = 0; k < 3; k++) {
                final var v = indices[t + k];
                // every triangle is on one side of the seam and uses the texture of that side
                assertTrue(shift > 0.0 ? coordinates[3 * v] >= SEAM - TOLERANCE
                        : coordinates[3 * v] <= SEAM + TOLERANCE);
                assertEquals(coordinates[3 * v] + shift, textureCoordinates[2 * v], TOLERANCE);
                assertEquals(coordinates[3 * v + 1], textureCoordinates[2 * v + 1], TOLERANCE);

                final var u = indices[t + (k + 1) % 3];
                if (Math.abs(coordinates[3 * v] - SEAM) <= TOLERANCE
                        && Math.abs(coordinates[3 * u] - SEAM) <= TOLERANCE) {
                    seamLength += Math.abs(coordinates[3 * u + 1] - coordinates[3 * v + 1]);
                }
            }
        }
        // the whole seam is covered once from each side, so no crack is open
        assertEquals(2.0, seamLength, TOLERANCE);
        assertTrue(welded(result).isManifold());
        assertEquals(1, boundaryLoops(welded(result)));
    }

    /**
     * Acceptance criterion 10: a large mesh is simplified quickly.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    @Timeout(20)
    void simplify_whenLargeMesh_finishesInTime() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.wavyGrid(400, 250);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(0.1);

        final var result = simplifier.simplify(mesh);

        assertEquals(200000, result.originalTriangles());
        assertTrue(result.triangles() <= 20000);
    }

    /**
     * Locked boundary vertices are not moved.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenBoundaryLocked_keepsBoundaryVertices()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.wavyGrid(20, 20);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setBoundaryLocked(true);
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(mesh);

        final var found = positions(result.mesh());
        final var coordinates = mesh.getCoordinates();
        var boundary = 0;
        for (var v = 0; v < mesh.getNumberOfVertices(); v++) {
            final var column = v % 21;
            final var row = v / 21;
            if (column == 0 || column == 20 || row == 0 || row == 20) {
                assertTrue(found.contains(Arrays.asList(coordinates[3 * v], coordinates[3 * v + 1],
                        coordinates[3 * v + 2])));
                boundary++;
            }
        }
        assertEquals(80, boundary);
        assertTrue(result.triangles() < mesh.getNumberOfTriangles());
    }

    /**
     * Locked seam vertices are not moved and keep their attributes.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSeamsLocked_keepsSeamVertices() throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setSeamsLocked(true);
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(MeshTestData.seamUnitSquareGrid(10, 10)).mesh();

        final var coordinates = result.getCoordinates();
        final var textureCoordinates = result.getTextureCoordinates();
        var seamVertices = 0;
        for (var v = 0; v < result.getNumberOfVertices(); v++) {
            if (coordinates[3 * v] == SEAM) {
                assertEquals(coordinates[3 * v + 1], textureCoordinates[2 * v + 1], TOLERANCE);
                seamVertices++;
            }
        }
        assertEquals(22, seamVertices);
    }

    /**
     * A cube with one normal per face keeps its split corners and stays closed.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCubeWithFaceNormals_keepsSplitCornersAndStaysClosed()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(FLAT_ERROR);

        final var result = simplifier.simplify(splitByFace(MeshTestData.subdividedCube(CUBE_QUADS)));

        assertEquals(24, result.vertices());
        assertTrue(result.triangles() <= 20);
        final var welded = welded(result.mesh());
        assertTrue(welded.isClosed());
        assertTrue(welded.isManifold());
        assertEquals(1.0, welded.getSignedVolume(), FLAT_ERROR);
    }

    /**
     * A hole of an open mesh keeps its shape when there is a maximum error.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenOpenMeshWithHole_keepsHole() throws LockedException, MeshSimplifierCancelledException {
        final var grid = MeshTestData.unitSquareGrid(10, 10);
        final var indices = grid.getIndices();
        final var kept = new int[indices.length];
        var length = 0;
        for (var t = 0; t < indices.length / 3; t++) {
            final var column = (t / 2) % 10;
            final var row = (t / 2) / 10;
            if (column < 4 || column > 5 || row < 4 || row > 5) {
                System.arraycopy(indices, 3 * t, kept, length, 3);
                length += 3;
            }
        }
        final var mesh = new TriangleMesh3D(grid.getCoordinates(), Arrays.copyOf(kept, length));
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(FLAT_ERROR);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() < mesh.getNumberOfTriangles());
        // the hole of 2x2 quads neither shrinks nor grows
        assertEquals(2, boundaryLoops(result.mesh()));
        assertEquals(0.96, result.mesh().getArea(), FLAT_ERROR);
        // 8 triangles are the minimum joining the corners of the square and those of the hole
        assertTrue(result.triangles() >= 8 && result.triangles() <= 16);
        assertTrue(result.maximumDistance() <= FLAT_ERROR);
    }

    /**
     * With a maximum error, original boundary vertices are within that error of the boundary of the result.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCurvedBoundaryAndMaximumError_keepsBoundary()
            throws LockedException, MeshSimplifierCancelledException {
        // a quarter of a ring, whose inner border is concave
        final var grid = MeshTestData.unitSquareGrid(20, 60);
        final var coordinates = grid.getCoordinates();
        for (var i = 0; i < coordinates.length; i += 3) {
            final var radius = 1.0 + coordinates[i];
            final var angle = 0.5 * Math.PI * coordinates[i + 1];
            coordinates[i] = radius * Math.cos(angle);
            coordinates[i + 1] = radius * Math.sin(angle);
        }
        final var mesh = new TriangleMesh3D(coordinates, grid.getIndices());
        final var maximumError = 0.01;
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(maximumError);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() < mesh.getNumberOfTriangles() / 10);
        final var simplified = result.mesh().getCoordinates();
        final var edges = result.mesh().getBoundaryEdges();
        for (final var v : new HashSet<>(Arrays.stream(mesh.getBoundaryEdges()).boxed().toList())) {
            var squaredDistance = Double.POSITIVE_INFINITY;
            for (var e = 0; e < edges.length; e += 2) {
                final var a = 3 * edges[e];
                final var b = 3 * edges[e + 1];
                squaredDistance = Math.min(squaredDistance, TriangleDistance.squaredDistanceToSegment(
                        coordinates[3 * v] - simplified[a], coordinates[3 * v + 1] - simplified[a + 1],
                        coordinates[3 * v + 2] - simplified[a + 2], simplified[b] - simplified[a],
                        simplified[b + 1] - simplified[a + 1], simplified[b + 2] - simplified[a + 2]));
            }
            assertTrue(Math.sqrt(squaredDistance) <= maximumError * (1.0 + FLAT_ERROR));
        }
    }

    /**
     * A relative error gives the same result as the equivalent absolute one.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenRelativeError_equalsAbsoluteError()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SMALL_SPHERE_LEVEL);
        final var relative = new QuadricEdgeCollapseMeshSimplifier();
        relative.setMaximumRelativeError(0.01);
        final var absolute = new QuadricEdgeCollapseMeshSimplifier();
        absolute.setMaximumError(0.01 * Math.sqrt(sizeSquared(mesh)));

        final var first = relative.simplify(mesh);
        final var second = absolute.simplify(mesh);

        assertTrue(first.triangles() < mesh.getNumberOfTriangles());
        assertArrayEquals(second.mesh().getCoordinates(), first.mesh().getCoordinates());
        assertArrayEquals(second.mesh().getIndices(), first.mesh().getIndices());
    }

    /**
     * With a target count and a ratio, the larger count applies.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCountAndRatio_usesLargerCount() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SMALL_SPHERE_LEVEL);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(100);
        simplifier.setTargetRatio(0.5);

        assertEquals(640, simplifier.simplify(mesh).triangles());

        simplifier.setTargetTriangles(800);
        assertEquals(800, simplifier.simplify(mesh).triangles());
    }

    /**
     * A ratio of one changes nothing.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenRatioIsOne_changesNothing() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.seamUnitSquareGrid(4, 4);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(1.0);

        final var result = simplifier.simplify(mesh);

        assertArrayEquals(mesh.getCoordinates(), result.mesh().getCoordinates());
        assertArrayEquals(mesh.getIndices(), result.mesh().getIndices());
        assertArrayEquals(mesh.getTextureCoordinates(), result.mesh().getTextureCoordinates());
        assertEquals(0.0, result.maximumDistance());
    }

    /**
     * A target of zero on a closed mesh gives the smallest closed mesh.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTargetIsZeroOnClosedMesh_returnsValidClosedMesh()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(MeshTestData.icosphere(SMALL_SPHERE_LEVEL));

        assertTrue(result.triangles() >= 4);
        assertTrue(result.triangles() < 20);
        assertTrue(result.mesh().isClosed());
        assertTrue(result.mesh().isManifold());
        assertTrue(result.mesh().getSignedVolume() > 0.0);
    }

    /**
     * A smaller normal deviation keeps at least as many triangles.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSmallerNormalDeviation_keepsAtLeastAsManyTriangles()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.wavyGrid(40, 40);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(0);
        final var wide = simplifier.simplify(mesh).triangles();

        simplifier.setMaximumNormalDeviation(Math.PI / 36.0);
        final var narrow = simplifier.simplify(mesh).triangles();

        assertTrue(narrow >= wide);
        assertTrue(narrow < mesh.getNumberOfTriangles());
    }

    /**
     * An empty mesh stays empty.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenEmptyMesh_returnsEmptyMesh() throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(FLAT_ERROR);

        final var result = simplifier.simplify(new TriangleMesh3D(new double[0], new int[0]));

        assertEquals(0, result.triangles());
        assertEquals(0, result.vertices());
        assertEquals(0.0, result.maximumDistance());
    }

    /**
     * Degenerate triangles do not make the run fail.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenOnlyDegenerateTriangles_doesNotFail()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 2, 0, 0},
                new int[]{0, 1, 2, 0, 0, 1});
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(0);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() <= 1);
        assertEquals(0.0, result.maximumDistance());
    }

    /**
     * Parts of a mesh joined by a triangle that touches them at single vertices are not separated.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenPartsJoinedAtSingleVertices_keepsThemJoined()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.linkedQuads();
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(0.1);

        final var withError = simplifier.simplify(mesh);

        assertArrayEquals(mesh.getIndices(), withError.mesh().getIndices());

        simplifier.setMaximumError(null);
        simplifier.setTargetTriangles(0);
        final var withTarget = simplifier.simplify(mesh);

        // the smallest mesh has one triangle for each quad and the one joining them
        assertEquals(3, withTarget.triangles());
        assertEquals(7, withTarget.vertices());
    }

    /**
     * A collinear triangle of a flat mesh does not end up facing the opposite side.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCollinearTriangle_doesNotInvertIt() throws LockedException, MeshSimplifierCancelledException {
        // vertices 2, 5 and 4 are collinear
        final var mesh = new TriangleMesh3D(new double[]{
                1, 0, 0, 5, -1, 0, 9, 1, 0,
                1, 5, 0, 5, 5, 0, 7, 3, 0,
                -1, 8, 0, 5, 7, 0, 7, 8, 0
        }, new int[]{0, 1, 3, 1, 4, 3, 1, 2, 4, 2, 5, 4, 3, 4, 6, 4, 7, 6, 4, 5, 8, 4, 8, 7});
        assertEquals(0.0, mesh.getTriangleArea(3));
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(6);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() <= 6);
        final var normals = result.mesh().getTriangleNormals();
        for (var t = 0; t < result.triangles(); t++) {
            assertTrue(normals[3 * t + 2] >= 0.0);
        }
    }

    /**
     * Vertices that no triangle uses are dropped.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenUnusedVertices_dropsThem() throws LockedException, MeshSimplifierCancelledException {
        final var mesh = new TriangleMesh3D(new double[]{9, 9, 9, 0, 0, 0, 1, 0, 0, 0, 1, 0},
                new int[]{1, 2, 3});
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(FLAT_ERROR);

        final var result = simplifier.simplify(mesh);

        assertEquals(4, result.originalVertices());
        assertEquals(3, result.vertices());
        assertEquals(1, result.triangles());
        assertEquals(0.0, result.maximumDistance());
    }

    /**
     * Separate components are simplified without joining them.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenTwoComponents_keepsBoth() throws LockedException, MeshSimplifierCancelledException {
        final var cube = MeshTestData.subdividedCube(4);
        final var first = cube.getCoordinates();
        final var vertices = cube.getNumberOfVertices();
        final var coordinates = Arrays.copyOf(first, 2 * first.length);
        for (var i = 0; i < first.length; i++) {
            coordinates[first.length + i] = first[i] + (i % 3 == 0 ? 3.0 : 0.0);
        }
        final var indices = cube.getIndices();
        final var both = Arrays.copyOf(indices, 2 * indices.length);
        for (var i = 0; i < indices.length; i++) {
            both[indices.length + i] = indices[i] + vertices;
        }
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(FLAT_ERROR);

        final var result = simplifier.simplify(new TriangleMesh3D(coordinates, both));

        assertTrue(result.triangles() <= 40);
        assertEquals(16, result.vertices());
        assertTrue(result.mesh().isClosed());
        assertEquals(2.0, result.mesh().getSignedVolume(), FLAT_ERROR);
    }

    /**
     * The maximum error is also met on a curved mesh with attributes, where flips can happen.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenWavyGridAndMaximumError_neverExceedsIt()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.wavyGrid(60, 60);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setBoundaryLocked(true);
        simplifier.setMaximumError(0.005);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() < mesh.getNumberOfTriangles() / 2);
        assertTrue(result.maximumDistance() <= 0.005);
    }

    /**
     * The crease angle is not set by default and can be set to any angle between 0 and PI, or removed.
     *
     * @throws LockedException never.
     */
    @Test
    void setCreaseAngle_whenValid_setsValue() throws LockedException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        assertNull(simplifier.getCreaseAngle());

        for (final var value : new double[]{0.0, CREASE_ANGLE, Math.PI}) {
            simplifier.setCreaseAngle(value);
            assertEquals(value, simplifier.getCreaseAngle());
        }

        simplifier.setCreaseAngle(null);
        assertNull(simplifier.getCreaseAngle());
    }

    /**
     * Invalid crease angles are rejected and the previous one is kept.
     *
     * @throws LockedException never.
     */
    @Test
    void setCreaseAngle_whenInvalid_throwsIllegalArgumentException() throws LockedException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setCreaseAngle(CREASE_ANGLE);

        for (final var value : new double[]{-0.1, Math.nextUp(Math.PI), Double.NaN, Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> simplifier.setCreaseAngle(value));
        }

        assertEquals(CREASE_ANGLE, simplifier.getCreaseAngle());
    }

    /**
     * The crease angle cannot be changed while running.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void setCreaseAngle_whenRunning_throwsLockedException()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetTriangles(0);
        final var starts = new ArrayList<MeshSimplifier>();
        simplifier.setListener(new MeshSimplifierListener() {
            @Override
            public void onSimplifyStart(final MeshSimplifier running) {
                assertThrows(LockedException.class, () -> simplifier.setCreaseAngle(CREASE_ANGLE));
                starts.add(running);
            }

            @Override
            public void onSimplifyEnd(final MeshSimplifier running) {
                // nothing to check
            }

            @Override
            public void onSimplifyProgressChange(final MeshSimplifier running, final float value) {
                // nothing to check
            }
        });

        simplifier.simplify(MeshTestData.icosphere(SMALL_SPHERE_LEVEL));

        assertEquals(1, starts.size());
        assertNull(simplifier.getCreaseAngle());
    }

    /**
     * Acceptance criterion 1 of issue 149: a sphere in groups keeps them without gaps.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSphereHasGroups_keepsGroupsWithoutGaps()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.icosphere(SPHERE_LEVEL);
        final var groups = new int[mesh.getNumberOfTriangles()];
        for (var t = 0; t < groups.length; t++) {
            groups[t] = t * SPHERE_GROUPS / groups.length;
        }
        mesh.setTriangleGroups(groups);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(mesh).mesh();

        assertEquals(20480, mesh.getNumberOfTriangles());
        assertTrue(result.getNumberOfTriangles() <= 2048);
        final var resultGroups = result.getTriangleGroups();
        assertEquals(result.getNumberOfTriangles(), resultGroups.length);
        final var indices = result.getIndices();
        final var vertexGroups = new HashMap<Integer, Integer>();
        final var found = new HashSet<Integer>();
        for (var i = 0; i < indices.length; i++) {
            final var group = resultGroups[i / 3];
            assertTrue(group >= 0 && group < SPHERE_GROUPS);
            found.add(group);
            assertEquals(group, vertexGroups.computeIfAbsent(indices[i], key -> group));
        }
        assertEquals(SPHERE_GROUPS, found.size());
        assertTrue(TriangleMesh3D.fromTriangles(result.toTriangles()).isClosed());
    }

    /**
     * Acceptance criterion 2 of issue 149: both groups of a square keep the same vertices on their border.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSquareHasTwoGroups_keepsBorderVerticesPaired()
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(
                MeshTestData.unitSquareGridWithGroups(SQUARE_QUADS, SQUARE_QUADS)).mesh();

        assertTrue(result.getNumberOfTriangles() <= 2000);
        final var coordinates = result.getCoordinates();
        final var indices = result.getIndices();
        final var groups = result.getTriangleGroups();
        final var borders = List.of(new HashSet<List<Double>>(), new HashSet<List<Double>>());
        for (var i = 0; i < indices.length; i++) {
            final var offset = 3 * indices[i];
            if (Math.abs(coordinates[offset] - SEAM) <= TOLERANCE) {
                borders.get(groups[i / 3]).add(Arrays.asList(coordinates[offset], coordinates[offset + 1],
                        coordinates[offset + 2]));
            }
        }
        assertFalse(borders.get(0).isEmpty());
        assertEquals(borders.get(0), borders.get(1));
    }

    /**
     * Acceptance criterion 3 of issue 149: extra attributes are interpolated at the new vertices.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenExtraAttributes_interpolatesThem()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.unitSquareGrid(SQUARE_QUADS, SQUARE_QUADS);
        final var coordinates = mesh.getCoordinates();
        final var extra = new float[EXTRA_COMPONENTS * mesh.getNumberOfVertices()];
        for (var i = 0; i < extra.length; i++) {
            final var v = i / EXTRA_COMPONENTS;
            extra[i] = (float) linear(i % EXTRA_COMPONENTS, coordinates[3 * v], coordinates[3 * v + 1]);
        }
        mesh.setExtraAttributes(extra, EXTRA_COMPONENTS);
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(mesh).mesh();

        assertTrue(result.getNumberOfTriangles() <= 2000);
        assertEquals(EXTRA_COMPONENTS, result.getExtraAttributeComponents());
        final var resultCoordinates = result.getCoordinates();
        final var resultExtra = result.getExtraAttributes();
        assertEquals(EXTRA_COMPONENTS * result.getNumberOfVertices(), resultExtra.length);
        for (var i = 0; i < resultExtra.length; i++) {
            final var v = i / EXTRA_COMPONENTS;
            assertEquals(linear(i % EXTRA_COMPONENTS, resultCoordinates[3 * v], resultCoordinates[3 * v + 1]),
                    resultExtra[i], EXTRA_TOLERANCE);
        }
    }

    /**
     * Acceptance criterion 4 of issue 149: a sphere with face normals is simplified with a crease angle.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSphereHasFaceNormalsAndCreaseAngle_meetsTarget()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.withFaceNormals(MeshTestData.uvSphere(UV_SEGMENTS, UV_RINGS));
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);
        simplifier.setCreaseAngle(CREASE_ANGLE);

        final var result = simplifier.simplify(mesh).mesh();

        assertEquals(20000, mesh.getNumberOfTriangles());
        assertTrue(result.getNumberOfTriangles() <= 2000);
        final var normals = result.getNormals();
        assertEquals(3 * result.getNumberOfVertices(), normals.length);
        for (var i = 0; i < normals.length; i += 3) {
            assertEquals(1.0, Math.hypot(Math.hypot(normals[i], normals[i + 1]), normals[i + 2]),
                    NORMAL_TOLERANCE);
        }
    }

    /**
     * Acceptance criterion 4 of issue 149: a cube keeps the normals of its faces with a crease angle.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenCubeHasFaceNormalsAndCreaseAngle_keepsFaceNormals()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.withFaceNormals(MeshTestData.subdividedCube(CUBE_QUADS));
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);
        simplifier.setCreaseAngle(CREASE_ANGLE);

        final var result = simplifier.simplify(mesh).mesh();

        assertTrue(result.getNumberOfTriangles() < mesh.getNumberOfTriangles());
        final var indices = result.getIndices();
        final var normals = result.getNormals();
        final var faceNormals = result.getTriangleNormals();
        for (var i = 0; i < indices.length; i++) {
            for (var axis = 0; axis < 3; axis++) {
                assertEquals(faceNormals[3 * (i / 3) + axis], normals[3 * indices[i] + axis], NORMAL_TOLERANCE);
            }
        }
        assertTrue(welded(result).isClosed());
    }

    /**
     * Without a crease angle, a sphere with face normals cannot be simplified.
     *
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    @Test
    void simplify_whenSphereHasFaceNormalsAndNoCreaseAngle_keepsAllTriangles()
            throws LockedException, MeshSimplifierCancelledException {
        final var mesh = MeshTestData.withFaceNormals(MeshTestData.uvSphere(UV_SEGMENTS, UV_RINGS));
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setTargetRatio(RATIO);

        final var result = simplifier.simplify(mesh);

        assertEquals(20000, result.triangles());
    }

    /**
     * Simplifies a flat square with a locked boundary and checks that only boundary vertices remain.
     *
     * @param mesh    square of area one.
     * @param columns number of columns of quads.
     * @param rows    number of rows of quads.
     * @param error   maximum error and area tolerance.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    private static void assertLockedSquare(final TriangleMesh3D mesh, final int columns, final int rows,
                                           final double error)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setBoundaryLocked(true);
        simplifier.setMaximumError(error);

        final var result = simplifier.simplify(mesh);

        final var boundary = 2 * (columns + rows);
        assertEquals(boundary, result.vertices());
        assertEquals(boundary - 2, result.triangles());
        final var found = positions(result.mesh());
        final var coordinates = mesh.getCoordinates();
        for (var v = 0; v < mesh.getNumberOfVertices(); v++) {
            final var column = v % (columns + 1);
            final var row = v / (columns + 1);
            if (column == 0 || column == columns || row == 0 || row == rows) {
                assertTrue(found.contains(Arrays.asList(coordinates[3 * v], coordinates[3 * v + 1],
                        coordinates[3 * v + 2])));
            }
        }
        assertEquals(1.0, result.mesh().getArea(), error);
        assertTrue(result.maximumDistance() <= error);
    }

    /**
     * Simplifies a subdivided unit cube and checks that it is still a closed outward cube.
     *
     * @param mesh   cube.
     * @param center centre of the cube.
     * @param error  maximum error and volume tolerance.
     * @throws LockedException                  never.
     * @throws MeshSimplifierCancelledException never.
     */
    private static void assertCube(final TriangleMesh3D mesh, final double[] center, final double error)
            throws LockedException, MeshSimplifierCancelledException {
        final var simplifier = new QuadricEdgeCollapseMeshSimplifier();
        simplifier.setMaximumError(error);

        final var result = simplifier.simplify(mesh);

        assertTrue(result.triangles() <= 20);
        assertTrue(result.mesh().isClosed());
        assertTrue(result.mesh().isManifold());
        final var coordinates = result.mesh().getCoordinates();
        final var indices = result.mesh().getIndices();
        final var normals = result.mesh().getTriangleNormals();
        for (var t = 0; t < result.triangles(); t++) {
            var dot = 0.0;
            for (var axis = 0; axis < 3; axis++) {
                dot += normals[3 * t + axis] * (coordinates[3 * indices[3 * t] + axis] - center[axis]);
            }
            assertTrue(dot > 0.0);
        }
        // volume relative to the centre, which keeps precision for translated cubes
        final var centered = result.mesh().getCoordinates();
        for (var i = 0; i < centered.length; i++) {
            centered[i] -= center[i % 3];
        }
        assertEquals(1.0, new TriangleMesh3D(centered, indices).getSignedVolume(), error);
    }

    /**
     * Rotates a mesh around the z and x axes and translates it.
     *
     * @param mesh   mesh without attributes.
     * @param angle  rotation angle.
     * @param offset translation along each axis.
     * @return the moved mesh.
     */
    private static TriangleMesh3D move(final TriangleMesh3D mesh, final double angle, final double offset) {
        final var coordinates = mesh.getCoordinates();
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        for (var i = 0; i < coordinates.length; i += 3) {
            final var x = cos * coordinates[i] - sin * coordinates[i + 1];
            final var y = sin * coordinates[i] + cos * coordinates[i + 1];
            final var z = coordinates[i + 2];
            coordinates[i] = x + offset;
            coordinates[i + 1] = cos * y - sin * z + offset;
            coordinates[i + 2] = sin * y + cos * z - offset;
        }
        return new TriangleMesh3D(coordinates, mesh.getIndices());
    }

    /**
     * Gets the positions of the vertices of a mesh.
     *
     * @param mesh mesh.
     * @return set of positions.
     */
    private static HashSet<List<Double>> positions(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        final var result = new HashSet<List<Double>>();
        for (var i = 0; i < coordinates.length; i += 3) {
            result.add(Arrays.asList(coordinates[i], coordinates[i + 1], coordinates[i + 2]));
        }
        return result;
    }

    /**
     * Gets a mesh where vertices at the same position are joined, ignoring attributes.
     *
     * @param mesh mesh.
     * @return welded mesh.
     */
    private static TriangleMesh3D welded(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var vertices = new HashMap<List<Double>, Integer>();
        final var result = new double[coordinates.length];
        for (var i = 0; i < indices.length; i++) {
            final var offset = 3 * indices[i];
            indices[i] = vertices.computeIfAbsent(Arrays.asList(coordinates[offset], coordinates[offset + 1],
                    coordinates[offset + 2]), key -> {
                        System.arraycopy(coordinates, offset, result, 3 * vertices.size(), 3);
                        return vertices.size();
                    });
        }
        return new TriangleMesh3D(Arrays.copyOf(result, 3 * vertices.size()), indices);
    }

    /**
     * Gets a mesh with one vertex for every vertex and face normal of a cube.
     *
     * @param mesh cube.
     * @return cube with split vertices and normals.
     */
    private static TriangleMesh3D splitByFace(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var faceNormals = mesh.getTriangleNormals();
        final var vertices = new HashMap<List<Double>, Integer>();
        final var newCoordinates = new double[3 * indices.length];
        final var normals = new double[3 * indices.length];
        for (var i = 0; i < indices.length; i++) {
            final var offset = 3 * indices[i];
            final var t = i / 3;
            final var nx = (double) Math.round(faceNormals[3 * t]);
            final var ny = (double) Math.round(faceNormals[3 * t + 1]);
            final var nz = (double) Math.round(faceNormals[3 * t + 2]);
            indices[i] = vertices.computeIfAbsent(Arrays.asList((double) offset, nx, ny, nz), key -> {
                final var v = vertices.size();
                System.arraycopy(coordinates, offset, newCoordinates, 3 * v, 3);
                normals[3 * v] = nx;
                normals[3 * v + 1] = ny;
                normals[3 * v + 2] = nz;
                return v;
            });
        }
        return new TriangleMesh3D(Arrays.copyOf(newCoordinates, 3 * vertices.size()), indices,
                Arrays.copyOf(normals, 3 * vertices.size()), null, 0, null, null);
    }

    /**
     * Counts the closed loops formed by the boundary edges of a mesh.
     *
     * @param mesh manifold mesh.
     * @return number of boundary loops.
     */
    private static int boundaryLoops(final TriangleMesh3D mesh) {
        final var indices = mesh.getIndices();
        final var edges = new HashSet<Long>();
        for (var i = 0; i < indices.length; i++) {
            final var next = i % 3 == 2 ? i - 2 : i + 1;
            edges.add((long) indices[i] << Integer.SIZE | indices[next]);
        }
        final var successors = new HashMap<Integer, Integer>();
        for (final var edge : edges) {
            final var from = (int) (edge >> Integer.SIZE);
            final var to = edge.intValue();
            if (!edges.contains((long) to << Integer.SIZE | from)) {
                successors.put(from, to);
            }
        }
        var loops = 0;
        while (!successors.isEmpty()) {
            var vertex = successors.keySet().iterator().next();
            while (vertex != null) {
                vertex = successors.remove(vertex);
            }
            loops++;
        }
        return loops;
    }

    /**
     * Evaluates one of the linear functions used as extra attributes.
     *
     * @param component index of the function.
     * @param x         abscissa.
     * @param y         ordinate.
     * @return value of the function.
     */
    private static double linear(final int component, final double x, final double y) {
        return (component + 1) * x + (component % 3 - 1.0) * y + 0.25 * component;
    }

    /**
     * Gets the squared diagonal of the bounding box of a mesh.
     *
     * @param mesh mesh.
     * @return squared diagonal.
     */
    private static double sizeSquared(final TriangleMesh3D mesh) {
        final var coordinates = mesh.getCoordinates();
        var result = 0.0;
        for (var axis = 0; axis < 3; axis++) {
            var minimum = Double.POSITIVE_INFINITY;
            var maximum = Double.NEGATIVE_INFINITY;
            for (var i = axis; i < coordinates.length; i += 3) {
                minimum = Math.min(minimum, coordinates[i]);
                maximum = Math.max(maximum, coordinates[i]);
            }
            result += (maximum - minimum) * (maximum - minimum);
        }
        return result;
    }
}
