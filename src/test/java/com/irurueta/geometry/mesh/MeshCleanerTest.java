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

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link MeshCleaner}.
 */
class MeshCleanerTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(1e-6, MeshCleaner.DEFAULT_TEXTURE_TOLERANCE, 0.0);
    }

    @Test
    void weld_whenUnitCubeWithUnsharedVertices_returns8VerticesAnd12Triangles() {
        final var mesh = unsharedCube(false);
        assertEquals(36, mesh.getNumberOfVertices());

        final var result = MeshCleaner.weld(mesh, 1e-9);

        assertEquals(8, result.mesh().getNumberOfVertices());
        assertEquals(12, result.mesh().getNumberOfTriangles());
        assertEquals(28, result.removedVertices());
        assertEquals(0, result.removedTriangles());
        assertEquals(0, result.changedTriangles());
    }

    @Test
    void weld_whenFacesHaveDifferentTextureCoordinates_keeps24Vertices() {
        final var result = MeshCleaner.weld(unsharedCube(true), 1e-9);

        assertEquals(24, result.mesh().getNumberOfVertices());
        assertEquals(12, result.mesh().getNumberOfTriangles());
        assertTrue(result.mesh().areTextureCoordinatesAvailable());
    }

    @Test
    void weld_whenMergingAcrossTextureSeams_returns8Vertices() {
        final var result = MeshCleaner.weld(unsharedCube(true), 1e-9, MeshCleaner.DEFAULT_TEXTURE_TOLERANCE, true);

        assertEquals(8, result.mesh().getNumberOfVertices());
    }

    @Test
    void weld_whenToleranceIsZero_mergesOnlyEqualCoordinates() {
        final var coordinates = new double[]{0, 0, 0, 0.001, 0, 0, 0, 0, 0, -0.0, 0, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 3, 1, 2});

        final var result = MeshCleaner.weld(mesh, 0.0);

        assertEquals(2, result.mesh().getNumberOfVertices());
        assertEquals(2, result.removedVertices());
        assertEquals(2, result.changedTriangles());
        assertArrayEquals(new int[]{0, 1, 0, 0, 1, 0}, result.mesh().getIndices());
    }

    @Test
    void weld_whenVertexWithinAndOutsideTolerance_mergesOnlyTheNearOne() {
        final var coordinates = new double[]{0, 0, 0, 0.001, 0, 0, 1, 0, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2});

        final var near = MeshCleaner.weld(mesh, 0.01);
        final var far = MeshCleaner.weld(mesh, 0.0001);

        assertEquals(2, near.mesh().getNumberOfVertices());
        assertEquals(1, near.changedTriangles());
        assertEquals(3, far.mesh().getNumberOfVertices());
        assertEquals(0, far.changedTriangles());
        assertEquals(0, far.removedVertices());
    }

    @Test
    void weld_whenMoreVerticesThanInitialNeighbors_mergesAll() {
        final var count = 40;
        final var coordinates = new double[count * 3];
        for (var i = 0; i < count; i++) {
            coordinates[i * 3] = i * 1e-6;
        }
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2});

        final var result = MeshCleaner.weld(mesh, 1.0);

        assertEquals(1, result.mesh().getNumberOfVertices());
        assertEquals(count - 1, result.removedVertices());
    }

    @Test
    void weld_whenOneOrTwoVertices_usesBruteForce() {
        final var one = new TriangleMesh3D(new double[]{1, 2, 3}, new int[0]);
        final var closeTwo = new TriangleMesh3D(new double[]{0, 0, 0, 0.001, 0, 0}, new int[0]);
        final var farTwo = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0}, new int[0]);
        final var seamTwo = new TriangleMesh3D(new double[]{0, 0, 0, 0, 0, 0}, new int[0], null, null, 0,
                new float[]{0, 0, 1, 1}, null);

        assertEquals(1, MeshCleaner.weld(one, 0.1).mesh().getNumberOfVertices());
        assertEquals(1, MeshCleaner.weld(closeTwo, 0.01).mesh().getNumberOfVertices());
        assertEquals(2, MeshCleaner.weld(farTwo, 0.01).mesh().getNumberOfVertices());
        assertEquals(2, MeshCleaner.weld(seamTwo, 0.01).mesh().getNumberOfVertices());
        assertEquals(1, MeshCleaner.weld(seamTwo, 0.01, 0.01, true).mesh().getNumberOfVertices());
    }

    @Test
    void weld_whenEmptyMesh_returnsEmptyCopy() {
        final var mesh = new TriangleMesh3D();

        final var result = MeshCleaner.weld(mesh, 0.1);

        assertEquals(0, result.mesh().getNumberOfVertices());
        assertEquals(0, result.removedVertices());
    }

    @Test
    void weld_whenVerticesMerged_keepsAttributesOfFirstVertex() {
        final var coordinates = new double[]{0, 0, 0, 0.001, 0, 0, 5, 5, 5};
        final var normals = new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
        final var colors = new float[]{0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f};
        final var tex = new float[]{0.5f, 0.5f, 0.5f, 0.5f, 0.1f, 0.1f};
        final var tex2 = new float[]{0.2f, 0.2f, 0.2f, 0.2f, 0.3f, 0.3f};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2}, normals, colors, 3, tex, tex2);

        final var result = MeshCleaner.weld(mesh, 0.01).mesh();

        assertEquals(2, result.getNumberOfVertices());
        assertArrayEquals(new double[]{0, 0, 0, 5, 5, 5}, result.getCoordinates());
        assertArrayEquals(new double[]{1, 0, 0, 0, 0, 1}, result.getNormals());
        assertArrayEquals(new float[]{0.1f, 0.2f, 0.3f, 0.7f, 0.8f, 0.9f}, result.getColors());
        assertEquals(3, result.getColorComponents());
        assertArrayEquals(new float[]{0.5f, 0.5f, 0.1f, 0.1f}, result.getTextureCoordinates());
        assertArrayEquals(new float[]{0.2f, 0.2f, 0.3f, 0.3f}, result.getTextureCoordinates2());
    }

    @Test
    void weld_whenSecondTextureSetDiffers_doesNotMerge() {
        final var coordinates = new double[]{0, 0, 0, 0, 0, 0, 0, 0, 0};
        final var tex = new float[]{0, 0, 0, 0, 0, 0};
        final var tex2 = new float[]{0, 0, 1, 1, 0, 0};
        final var mesh = new TriangleMesh3D(coordinates, new int[]{0, 1, 2}, null, null, 0, tex, tex2);

        assertEquals(2, MeshCleaner.weld(mesh, 0.0).mesh().getNumberOfVertices());
        assertEquals(2, MeshCleaner.weld(mesh, 0.1).mesh().getNumberOfVertices());
        assertEquals(1, MeshCleaner.weld(mesh, 0.1, 0.1, true).mesh().getNumberOfVertices());
    }

    @Test
    void weld_whenCalled_leavesInputUnchanged() {
        final var mesh = unsharedCube(true);
        final var coordinates = mesh.getCoordinates();
        final var indices = mesh.getIndices();
        final var tex = mesh.getTextureCoordinates();

        MeshCleaner.weld(mesh, 1e-9);

        assertArrayEquals(coordinates, mesh.getCoordinates());
        assertArrayEquals(indices, mesh.getIndices());
        assertArrayEquals(tex, mesh.getTextureCoordinates());
    }

    @Test
    void weld_whenToleranceIsNegative_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.weld(mesh, -1.0));
        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.weld(mesh, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.weld(mesh, 0.0, -1.0, false));
        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.weld(mesh, 0.0, Double.NaN, false));
    }

    @Test
    void removeDegenerateTriangles_whenRepeatedIndexAndCollinearTriangles_removes2() {
        final var coordinates = Arrays.copyOf(MeshTestData.cubeCoordinates(), 27);
        coordinates[24] = 2.0;
        final var indices = Arrays.copyOf(MeshTestData.cubeIndices(), 42);
        indices[36] = 0;
        indices[37] = 0;
        indices[38] = 1;
        indices[39] = 0;
        indices[40] = 1;
        indices[41] = 8;
        final var mesh = new TriangleMesh3D(coordinates, indices);

        final var result = MeshCleaner.removeDegenerateTriangles(mesh);

        assertEquals(12, result.mesh().getNumberOfTriangles());
        assertEquals(2, result.removedTriangles());
        assertEquals(0, result.removedVertices());
        assertEquals(9, result.mesh().getNumberOfVertices());
        assertArrayEquals(MeshTestData.cubeIndices(), result.mesh().getIndices());
    }

    @Test
    void removeDegenerateTriangles_whenCustomAreaThreshold_removesSmallTriangles() {
        final var mesh = new TriangleMesh3D(MeshTestData.gridCoordinates(2, 2), MeshTestData.gridIndices(2, 2));

        assertEquals(0, MeshCleaner.removeDegenerateTriangles(mesh, 0.4).removedTriangles());
        assertEquals(8, MeshCleaner.removeDegenerateTriangles(mesh, 0.5).removedTriangles());
    }

    @Test
    void removeDegenerateTriangles_whenCalled_leavesInputUnchanged() {
        final var mesh = cube();
        final var indices = mesh.getIndices();

        MeshCleaner.removeDegenerateTriangles(mesh, 10.0);

        assertArrayEquals(indices, mesh.getIndices());
        assertArrayEquals(MeshTestData.cubeCoordinates(), mesh.getCoordinates());
    }

    @Test
    void removeDegenerateTriangles_whenAreaThresholdIsInvalid_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.removeDegenerateTriangles(mesh, -1.0));
        assertThrows(IllegalArgumentException.class,
                () -> MeshCleaner.removeDegenerateTriangles(mesh, Double.NaN));
    }

    @Test
    void removeDuplicatedTriangles_whenRotatedCopy_keepsFirst() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{0, 1, 2, 2, 0, 1});

        final var result = MeshCleaner.removeDuplicatedTriangles(mesh);

        assertEquals(1, result.removedTriangles());
        assertArrayEquals(new int[]{0, 1, 2}, result.mesh().getIndices());
        assertEquals(8, result.mesh().getNumberOfVertices());
    }

    @Test
    void removeDuplicatedTriangles_whenFlippedCopy_keepsFirst() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{0, 1, 2, 0, 2, 1});

        final var result = MeshCleaner.removeDuplicatedTriangles(mesh);

        assertEquals(1, result.removedTriangles());
        assertArrayEquals(new int[]{0, 1, 2}, result.mesh().getIndices());
    }

    @Test
    void removeDuplicatedTriangles_whenNoDuplicates_removesNothing() {
        final var result = MeshCleaner.removeDuplicatedTriangles(cube());

        assertEquals(0, result.removedTriangles());
        assertArrayEquals(MeshTestData.cubeIndices(), result.mesh().getIndices());
    }

    @Test
    void removeDuplicatedTriangles_whenCalled_leavesInputUnchanged() {
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{0, 1, 2, 0, 2, 1});

        MeshCleaner.removeDuplicatedTriangles(mesh);

        assertArrayEquals(new int[]{0, 1, 2, 0, 2, 1}, mesh.getIndices());
    }

    @Test
    void removeUnreferencedVertices_whenCubeHas3ExtraVertices_returns8VerticesWithMatchingAttributes() {
        final var numVertices = 11;
        final var coordinates = new double[numVertices * 3];
        final var normals = new double[numVertices * 3];
        final var colors = new float[numVertices * 3];
        final var cube = MeshTestData.cubeCoordinates();
        // vertex 0 is unused, cube vertices are 1..8, vertices 9 and 10 are unused
        for (var v = 0; v < numVertices; v++) {
            for (var k = 0; k < 3; k++) {
                if (v >= 1 && v <= 8) {
                    coordinates[v * 3 + k] = cube[(v - 1) * 3 + k];
                } else {
                    coordinates[v * 3 + k] = 10 + v;
                }
                normals[v * 3 + k] = v;
                colors[v * 3 + k] = v / 100f;
            }
        }
        final var indices = MeshTestData.cubeIndices();
        for (var i = 0; i < indices.length; i++) {
            indices[i]++;
        }
        final var mesh = new TriangleMesh3D(coordinates, indices, normals, colors, 3, null, null);

        final var result = MeshCleaner.removeUnreferencedVertices(mesh);

        final var cleaned = result.mesh();
        assertEquals(8, cleaned.getNumberOfVertices());
        assertEquals(3, result.removedVertices());
        assertEquals(0, result.removedTriangles());
        assertArrayEquals(cube, cleaned.getCoordinates());
        assertArrayEquals(MeshTestData.cubeIndices(), cleaned.getIndices());
        final var newNormals = cleaned.getNormals();
        final var newColors = cleaned.getColors();
        for (var v = 0; v < 8; v++) {
            assertEquals(v + 1, newNormals[v * 3], 0.0);
            assertEquals((v + 1) / 100f, newColors[v * 3 + 2], 0.0f);
        }
        assertFalse(cleaned.areTextureCoordinatesAvailable());
    }

    @Test
    void removeUnreferencedVertices_whenCalled_leavesInputUnchanged() {
        final var coordinates = Arrays.copyOf(MeshTestData.cubeCoordinates(), 27);
        final var mesh = new TriangleMesh3D(coordinates, MeshTestData.cubeIndices());

        MeshCleaner.removeUnreferencedVertices(mesh);

        assertEquals(9, mesh.getNumberOfVertices());
        assertArrayEquals(coordinates, mesh.getCoordinates());
    }

    @Test
    void removeSmallComponents_whenMinimum2_keepsOnlyCube() {
        final var result = MeshCleaner.removeSmallComponents(cubeAndTriangle(), 2);

        assertEquals(12, result.mesh().getNumberOfTriangles());
        assertEquals(1, result.removedTriangles());
        assertEquals(11, result.mesh().getNumberOfVertices());
        assertEquals(0, result.removedVertices());
    }

    @Test
    void removeSmallComponents_whenMinimum1_keepsBoth() {
        final var result = MeshCleaner.removeSmallComponents(cubeAndTriangle(), 1);

        assertEquals(13, result.mesh().getNumberOfTriangles());
        assertEquals(0, result.removedTriangles());
    }

    @Test
    void removeSmallComponents_whenAreaFractionIsLarge_removesSmallComponent() {
        final var mesh = cubeAndTriangle();

        assertEquals(1, MeshCleaner.removeSmallComponents(mesh, 0, 0.1).removedTriangles());
        assertEquals(0, MeshCleaner.removeSmallComponents(mesh, 0, 0.01).removedTriangles());
    }

    @Test
    void removeSmallComponents_whenTotalAreaIsZero_keepsEverything() {
        final var mesh = new TriangleMesh3D(new double[]{0, 0, 0, 1, 0, 0, 2, 0, 0, 3, 0, 0},
                new int[]{0, 1, 2, 1, 2, 3});

        final var result = MeshCleaner.removeSmallComponents(mesh, 0, 0.5);

        assertEquals(0, result.removedTriangles());
    }

    @Test
    void removeSmallComponents_whenTriangleRepeatsIndex_keepsIt() {
        final var indices = Arrays.copyOf(MeshTestData.cubeIndices(), 39);
        indices[36] = 0;
        indices[37] = 0;
        indices[38] = 1;
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), indices);

        final var result = MeshCleaner.removeSmallComponents(mesh, 100);

        assertEquals(12, result.removedTriangles());
        assertArrayEquals(new int[]{0, 0, 1}, result.mesh().getIndices());
    }

    @Test
    void removeSmallComponents_whenCalled_leavesInputUnchanged() {
        final var mesh = cubeAndTriangle();
        final var indices = mesh.getIndices();

        MeshCleaner.removeSmallComponents(mesh, 2);

        assertArrayEquals(indices, mesh.getIndices());
    }

    @Test
    void removeSmallComponents_whenMinTrianglesIsNegative_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.removeSmallComponents(mesh, -1));
    }

    @Test
    void removeSmallComponents_whenAreaFractionIsGreaterThan1_throwsIllegalArgumentException() {
        final var mesh = cube();

        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.removeSmallComponents(mesh, 1, 1.5));
        assertThrows(IllegalArgumentException.class, () -> MeshCleaner.removeSmallComponents(mesh, 1, -0.5));
        assertThrows(IllegalArgumentException.class,
                () -> MeshCleaner.removeSmallComponents(mesh, 1, Double.NaN));
    }

    @Test
    void orientConsistently_whenCubeHas5FlippedTriangles_pointsOutwards() {
        final var indices = flip(MeshTestData.cubeIndices(), 0, 3, 5, 8, 10);
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), indices);

        final var result = MeshCleaner.orientConsistently(mesh);

        final var cleaned = result.mesh();
        assertEquals(5, result.changedTriangles());
        assertEquals(1.0, cleaned.getSignedVolume(), ABSOLUTE_ERROR);
        assertArrayEquals(MeshTestData.cubeIndices(), cleaned.getIndices());
        final var normal = new double[3];
        for (var t = 0; t < 12; t++) {
            cleaned.triangleNormal(t, normal);
            final var triangle = cleaned.getTriangle(t);
            var dot = 0.0;
            for (var k = 0; k < 3; k++) {
                final var centroid = (cleaned.getCoordinates()[triangle[0] * 3 + k]
                        + cleaned.getCoordinates()[triangle[1] * 3 + k]
                        + cleaned.getCoordinates()[triangle[2] * 3 + k]) / 3.0;
                dot += normal[k] * (centroid - 0.5);
            }
            assertTrue(dot > 0.0);
        }
    }

    @Test
    void orientConsistently_whenCubeIsInsideOut_flipsAll() {
        final var all = new int[12];
        for (var t = 0; t < 12; t++) {
            all[t] = t;
        }
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), flip(MeshTestData.cubeIndices(), all));

        final var result = MeshCleaner.orientConsistently(mesh);

        assertEquals(12, result.changedTriangles());
        assertEquals(1.0, result.mesh().getSignedVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void orientConsistently_whenSmallCubeIsFarFromOrigin_pointsOutwards() {
        final var side = 0.125;
        final var offset = new double[]{4194304.0, 524288.0, 128.0};
        final var cube = MeshTestData.cubeCoordinates();
        final var all = new int[12];
        for (var t = 0; t < 12; t++) {
            all[t] = t;
        }
        // several placements, because rounding makes the sign of an origin based volume random
        for (var step = 0; step < 50; step++) {
            final var coordinates = new double[cube.length];
            for (var i = 0; i < cube.length; i++) {
                coordinates[i] = offset[i % 3] + step * 1234.5678 + side * cube[i];
            }
            final var outwards = new TriangleMesh3D(coordinates, MeshTestData.cubeIndices());
            final var inwards = new TriangleMesh3D(coordinates, flip(MeshTestData.cubeIndices(), all));

            assertEquals(0, MeshCleaner.orientConsistently(outwards).changedTriangles());
            final var result = MeshCleaner.orientConsistently(inwards);
            assertEquals(12, result.changedTriangles());
            assertArrayEquals(MeshTestData.cubeIndices(), result.mesh().getIndices());
        }
    }

    @Test
    void orientConsistently_whenCubeIsConsistent_flipsNone() {
        final var result = MeshCleaner.orientConsistently(cube());

        assertEquals(0, result.changedTriangles());
        assertArrayEquals(MeshTestData.cubeIndices(), result.mesh().getIndices());
    }

    @Test
    void orientConsistently_whenOpenGridHasOneFlippedTriangle_flipsOne() {
        final var indices = flip(MeshTestData.gridIndices(2, 2), 3);
        final var mesh = new TriangleMesh3D(MeshTestData.gridCoordinates(2, 2), indices);

        final var result = MeshCleaner.orientConsistently(mesh);

        assertEquals(1, result.changedTriangles());
        assertArrayEquals(MeshTestData.gridIndices(2, 2), result.mesh().getIndices());
    }

    @Test
    void orientConsistently_whenOpenGridStartsWithFlippedTriangle_keepsMajority() {
        final var indices = flip(MeshTestData.gridIndices(2, 2), 0);
        final var mesh = new TriangleMesh3D(MeshTestData.gridCoordinates(2, 2), indices);

        final var result = MeshCleaner.orientConsistently(mesh);

        assertEquals(1, result.changedTriangles());
        assertArrayEquals(MeshTestData.gridIndices(2, 2), result.mesh().getIndices());
    }

    @Test
    void orientConsistently_whenTwoCubes_orientsEachIndependently() {
        final var all = new int[12];
        for (var t = 0; t < 12; t++) {
            all[t] = 12 + t;
        }
        final var indices = flip(flip(MeshTestData.twoCubesIndices(), all), 0);
        final var mesh = new TriangleMesh3D(MeshTestData.twoCubesCoordinates(), indices);

        final var result = MeshCleaner.orientConsistently(mesh);

        assertEquals(13, result.changedTriangles());
        assertEquals(2.0, result.mesh().getSignedVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void orientConsistently_whenSharedEdgeMesh_doesNotThrow() {
        final var mesh = new TriangleMesh3D(MeshTestData.sharedEdgeCoordinates(), MeshTestData.sharedEdgeIndices());

        final var result = assertDoesNotThrow(() -> MeshCleaner.orientConsistently(mesh));

        assertEquals(3, result.mesh().getNumberOfTriangles());
    }

    @Test
    void orientConsistently_whenMobiusStrip_ignoresContradiction() {
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 2, 0, 0, 3, 0, 0, 0, 1, 0, 1, 1, 0, 2, 1, 0,
                3, 1, 0};
        // strip of 6 triangles whose last triangle is glued to the first with a twist
        final var indices = new int[]{0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
                3, 0, 4, 3, 4, 7};
        final var mesh = new TriangleMesh3D(coordinates, indices);

        final var result = assertDoesNotThrow(() -> MeshCleaner.orientConsistently(mesh));

        assertEquals(8, result.mesh().getNumberOfTriangles());
    }

    @Test
    void orientConsistently_whenTriangleRepeatsIndex_leavesItUntouched() {
        final var indices = Arrays.copyOf(MeshTestData.cubeIndices(), 39);
        indices[36] = 0;
        indices[37] = 0;
        indices[38] = 1;
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), indices);

        final var result = MeshCleaner.orientConsistently(mesh);

        assertEquals(0, result.changedTriangles());
        assertArrayEquals(indices, result.mesh().getIndices());
    }

    @Test
    void orientConsistently_whenCalled_leavesInputUnchanged() {
        final var indices = flip(MeshTestData.cubeIndices(), 0, 1);
        final var mesh = new TriangleMesh3D(MeshTestData.cubeCoordinates(), indices);

        MeshCleaner.orientConsistently(mesh);

        assertArrayEquals(indices, mesh.getIndices());
    }

    @Test
    void operations_whenMeshIsNull_throwNullPointerException() {
        assertThrows(NullPointerException.class, () -> MeshCleaner.weld(null, 0.0));
        assertThrows(NullPointerException.class, () -> MeshCleaner.removeDegenerateTriangles(null));
        assertThrows(NullPointerException.class, () -> MeshCleaner.removeDuplicatedTriangles(null));
        assertThrows(NullPointerException.class, () -> MeshCleaner.removeUnreferencedVertices(null));
        assertThrows(NullPointerException.class, () -> MeshCleaner.removeSmallComponents(null, 1));
        assertThrows(NullPointerException.class, () -> MeshCleaner.orientConsistently(null));
    }

    @Test
    void weld_whenGroupsAndExtraAttributes_keepsGroupsAndAttributesOfFirstVertex() {
        // vertices 3 and 4 are copies of vertices 1 and 2, used by a triangle of another group
        final var coordinates = new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0};
        final var mesh = withGroupsAndExtraAttributes(
                new TriangleMesh3D(coordinates, new int[]{0, 1, 2, 3, 5, 4}), 7, -3);

        final var result = MeshCleaner.weld(mesh, 1e-9).mesh();

        assertArrayEquals(new int[]{0, 1, 2, 1, 3, 2}, result.getIndices());
        assertArrayEquals(new int[]{7, -3}, result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(extraAttributes(0, 1, 2, 5), result.getExtraAttributes());
    }

    @Test
    void removeDegenerateTriangles_whenGroupsAndExtraAttributes_keepsThoseOfRemainingTriangles() {
        final var mesh = withGroupsAndExtraAttributes(
                new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{0, 1, 2, 0, 0, 1, 0, 2, 3}), 1, 2, 3);

        final var result = MeshCleaner.removeDegenerateTriangles(mesh).mesh();

        assertArrayEquals(new int[]{1, 3}, result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(mesh.getExtraAttributes(), result.getExtraAttributes());
    }

    @Test
    void removeDuplicatedTriangles_whenGroupsAndExtraAttributes_keepsGroupOfFirstTriangle() {
        final var mesh = withGroupsAndExtraAttributes(
                new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{0, 1, 2, 2, 0, 1, 0, 2, 3}), 1, 2, 3);

        final var result = MeshCleaner.removeDuplicatedTriangles(mesh).mesh();

        assertArrayEquals(new int[]{1, 3}, result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(mesh.getExtraAttributes(), result.getExtraAttributes());
    }

    @Test
    void removeUnreferencedVertices_whenGroupsAndExtraAttributes_compactsExtraAttributes() {
        final var mesh = withGroupsAndExtraAttributes(
                new TriangleMesh3D(MeshTestData.cubeCoordinates(), new int[]{1, 2, 3}), 4);

        final var result = MeshCleaner.removeUnreferencedVertices(mesh).mesh();

        assertArrayEquals(new int[]{4}, result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(extraAttributes(1, 2, 3), result.getExtraAttributes());
    }

    @Test
    void removeSmallComponents_whenGroupsAndExtraAttributes_keepsThoseOfRemainingTriangles() {
        final var groups = new int[13];
        for (var t = 0; t < groups.length; t++) {
            groups[t] = t;
        }
        final var mesh = withGroupsAndExtraAttributes(cubeAndTriangle(), groups);

        final var result = MeshCleaner.removeSmallComponents(mesh, 2).mesh();

        assertArrayEquals(Arrays.copyOf(groups, 12), result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(mesh.getExtraAttributes(), result.getExtraAttributes());
    }

    @Test
    void orientConsistently_whenGroupsAndExtraAttributes_keepsThem() {
        final var indices = flip(MeshTestData.gridIndices(2, 2), 3);
        final var mesh = withGroupsAndExtraAttributes(
                new TriangleMesh3D(MeshTestData.gridCoordinates(2, 2), indices), 1, 1, 2, 2, 3, 3, 4, 4);

        final var result = MeshCleaner.orientConsistently(mesh).mesh();

        assertArrayEquals(new int[]{1, 1, 2, 2, 3, 3, 4, 4}, result.getTriangleGroups());
        assertEquals(2, result.getExtraAttributeComponents());
        assertArrayEquals(mesh.getExtraAttributes(), result.getExtraAttributes());
    }

    @Test
    void operations_whenNoGroupsNorExtraAttributes_leaveThemAbsent() {
        final var mesh = cube();
        final var results = List.of(MeshCleaner.weld(mesh, 1e-9), MeshCleaner.removeDegenerateTriangles(mesh),
                MeshCleaner.removeDuplicatedTriangles(mesh), MeshCleaner.removeUnreferencedVertices(mesh),
                MeshCleaner.removeSmallComponents(mesh, 2), MeshCleaner.orientConsistently(mesh));

        for (final var result : results) {
            assertFalse(result.mesh().areTriangleGroupsAvailable());
            assertFalse(result.mesh().areExtraAttributesAvailable());
            assertEquals(0, result.mesh().getExtraAttributeComponents());
        }
    }

    private static TriangleMesh3D cube() {
        return new TriangleMesh3D(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());
    }

    private static TriangleMesh3D cubeAndTriangle() {
        final var coordinates = Arrays.copyOf(MeshTestData.cubeCoordinates(), 33);
        coordinates[24] = 5;
        coordinates[27] = 6;
        coordinates[30] = 5;
        coordinates[31] = 1;
        final var indices = Arrays.copyOf(MeshTestData.cubeIndices(), 39);
        indices[36] = 8;
        indices[37] = 9;
        indices[38] = 10;
        return new TriangleMesh3D(coordinates, indices);
    }

    private static TriangleMesh3D unsharedCube(final boolean textures) {
        final var cubeCoordinates = MeshTestData.cubeCoordinates();
        final var cubeIndices = MeshTestData.cubeIndices();
        final var coordinates = new double[cubeIndices.length * 3];
        final var indices = new int[cubeIndices.length];
        final var tex = new float[cubeIndices.length * 2];
        for (var i = 0; i < cubeIndices.length; i++) {
            System.arraycopy(cubeCoordinates, cubeIndices[i] * 3, coordinates, i * 3, 3);
            indices[i] = i;
            // two triangles per face
            tex[i * 2] = (i / 6) * 0.1f;
            tex[i * 2 + 1] = 0.5f;
        }
        return new TriangleMesh3D(coordinates, indices, null, null, 0, textures ? tex : null, null);
    }

    private static TriangleMesh3D withGroupsAndExtraAttributes(final TriangleMesh3D mesh, final int... groups) {
        final var vertices = new int[mesh.getNumberOfVertices()];
        for (var v = 0; v < vertices.length; v++) {
            vertices[v] = v;
        }
        mesh.setTriangleGroups(groups);
        mesh.setExtraAttributes(extraAttributes(vertices), 2);
        return mesh;
    }

    private static float[] extraAttributes(final int... vertices) {
        final var result = new float[vertices.length * 2];
        for (var i = 0; i < vertices.length; i++) {
            result[i * 2] = vertices[i];
            result[i * 2 + 1] = -0.5f * vertices[i];
        }
        return result;
    }

    private static int[] flip(final int[] indices, final int... triangles) {
        final var result = indices.clone();
        for (final var t : triangles) {
            final var tmp = result[t * 3 + 1];
            result[t * 3 + 1] = result[t * 3 + 2];
            result[t * 3 + 2] = tmp;
        }
        return result;
    }
}
