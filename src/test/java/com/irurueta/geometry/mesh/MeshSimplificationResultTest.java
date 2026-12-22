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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link MeshSimplificationResult}.
 */
class MeshSimplificationResultTest {

    /**
     * Number of vertices of the input mesh.
     */
    private static final int ORIGINAL_VERTICES = 8;

    /**
     * Number of triangles of the input mesh.
     */
    private static final int ORIGINAL_TRIANGLES = 12;

    /**
     * Number of vertices of the output mesh.
     */
    private static final int VERTICES = 4;

    /**
     * Number of triangles of the output mesh.
     */
    private static final int TRIANGLES = 2;

    /**
     * Maximum distance.
     */
    private static final double MAXIMUM_DISTANCE = 0.5;

    /**
     * Mean distance.
     */
    private static final double MEAN_DISTANCE = 0.25;

    /**
     * Valid values are exposed by the components.
     */
    @Test
    void constructor_whenValidValues_exposesComponents() {
        final var mesh = new TriangleMesh3D();

        final var result = new MeshSimplificationResult(mesh, ORIGINAL_VERTICES, ORIGINAL_TRIANGLES, VERTICES,
                TRIANGLES, MAXIMUM_DISTANCE, MEAN_DISTANCE);

        assertSame(mesh, result.mesh());
        assertEquals(ORIGINAL_VERTICES, result.originalVertices());
        assertEquals(ORIGINAL_TRIANGLES, result.originalTriangles());
        assertEquals(VERTICES, result.vertices());
        assertEquals(TRIANGLES, result.triangles());
        assertEquals(MAXIMUM_DISTANCE, result.maximumDistance());
        assertEquals(MEAN_DISTANCE, result.meanDistance());
    }

    /**
     * Zero counts and distances are accepted.
     */
    @Test
    void constructor_whenZeroValues_succeeds() {
        final var result = new MeshSimplificationResult(new TriangleMesh3D(), 0, 0, 0, 0, 0.0, 0.0);

        assertEquals(0, result.triangles());
        assertEquals(0.0, result.maximumDistance());
    }

    /**
     * Infinite distances, which a mesh without triangles has, are accepted.
     */
    @Test
    void constructor_whenInfiniteDistances_succeeds() {
        final var result = new MeshSimplificationResult(new TriangleMesh3D(), 0, 0, 0, 0,
                Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);

        assertEquals(Double.POSITIVE_INFINITY, result.maximumDistance());
        assertEquals(Double.POSITIVE_INFINITY, result.meanDistance());
    }

    /**
     * A null mesh is rejected.
     */
    @Test
    void constructor_whenNullMesh_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new MeshSimplificationResult(null, 0, 0, 0, 0, 0.0, 0.0));
    }

    /**
     * Any negative count is rejected.
     *
     * @param originalVertices  number of vertices of the input mesh.
     * @param originalTriangles number of triangles of the input mesh.
     * @param vertices          number of vertices of the output mesh.
     * @param triangles         number of triangles of the output mesh.
     */
    @ParameterizedTest
    @CsvSource({"-1,0,0,0", "0,-1,0,0", "0,0,-1,0", "0,0,0,-1"})
    void constructor_whenNegativeCount_throwsIllegalArgumentException(
            final int originalVertices, final int originalTriangles, final int vertices, final int triangles) {
        final var mesh = new TriangleMesh3D();

        assertThrows(IllegalArgumentException.class, () -> new MeshSimplificationResult(mesh, originalVertices,
                originalTriangles, vertices, triangles, 0.0, 0.0));
    }

    /**
     * A negative or NaN maximum distance is rejected.
     *
     * @param distance invalid distance.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-1.0, Double.NaN})
    void constructor_whenInvalidMaximumDistance_throwsIllegalArgumentException(final double distance) {
        final var mesh = new TriangleMesh3D();

        assertThrows(IllegalArgumentException.class,
                () -> new MeshSimplificationResult(mesh, 0, 0, 0, 0, distance, 0.0));
    }

    /**
     * A negative or NaN mean distance is rejected.
     *
     * @param distance invalid distance.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-1.0, Double.NaN})
    void constructor_whenInvalidMeanDistance_throwsIllegalArgumentException(final double distance) {
        final var mesh = new TriangleMesh3D();

        assertThrows(IllegalArgumentException.class,
                () -> new MeshSimplificationResult(mesh, 0, 0, 0, 0, 0.0, distance));
    }
}
