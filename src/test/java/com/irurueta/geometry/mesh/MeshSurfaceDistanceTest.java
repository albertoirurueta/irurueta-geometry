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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Random;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Tests {@link MeshSurfaceDistance}.
 */
class MeshSurfaceDistanceTest {

    /**
     * Tolerance of comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Seed of the random data.
     */
    private static final long SEED = 1234L;

    /**
     * Number of random points.
     */
    private static final int POINTS = 500;

    /**
     * Checks that no points give zero distances.
     */
    @Test
    void measure_whenNoPoints_returnsZero() {
        final var surface = new MeshSurfaceDistance(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        assertEquals(new MeshSurfaceDistance.Distances(0.0, 0.0), surface.measure(new double[0]));
    }

    /**
     * Checks that a surface without triangles is infinitely far.
     */
    @Test
    void measure_whenNoTriangles_returnsInfinity() {
        final var surface = new MeshSurfaceDistance(new double[0], new int[0]);

        final var result = surface.measure(new double[]{1, 2, 3});

        assertEquals(Double.POSITIVE_INFINITY, result.maximum());
        assertEquals(Double.POSITIVE_INFINITY, result.mean());
        assertEquals(new MeshSurfaceDistance.Distances(0.0, 0.0), surface.measure(new double[0]));
    }

    /**
     * Checks the maximum and mean distances to a cube.
     */
    @Test
    void measure_whenPointsAroundCube_returnsMaximumAndMean() {
        final var surface = new MeshSurfaceDistance(MeshTestData.cubeCoordinates(), MeshTestData.cubeIndices());

        final var result = surface.measure(new double[]{0.5, 0.5, 3.0, 0.5, 0.5, 0.5, -1.0, 0.5, 0.5, 1, 1, 1});

        assertEquals(2.0, result.maximum(), ABSOLUTE_ERROR);
        assertEquals((2.0 + 0.5 + 1.0) / 4.0, result.mean(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the tree gives the same results as comparing every point with every triangle.
     *
     * @param triangles number of random triangles.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 5, 100, 2000})
    void squaredDistance_whenRandomTriangles_matchesBruteForce(final int triangles) {
        final var random = new Random(SEED);
        final var coordinates = new double[triangles * 9];
        final var indices = new int[triangles * 3];
        for (var t = 0; t < triangles; t++) {
            final var x = random.nextDouble();
            final var y = random.nextDouble();
            final var z = random.nextDouble();
            for (var corner = 0; corner < 3; corner++) {
                final var vertex = 3 * t + corner;
                indices[vertex] = vertex;
                coordinates[3 * vertex] = x + 0.1 * random.nextDouble();
                coordinates[3 * vertex + 1] = y + 0.1 * random.nextDouble();
                coordinates[3 * vertex + 2] = z + 0.1 * random.nextDouble();
            }
        }

        assertMatchesBruteForce(coordinates, indices, random);
    }

    /**
     * Checks that the tree handles many triangles having equal centroid coordinates.
     */
    @Test
    void squaredDistance_whenFlatGrid_matchesBruteForce() {
        assertMatchesBruteForce(MeshTestData.gridCoordinates(20, 15), MeshTestData.gridIndices(20, 15),
                new Random(SEED));
    }

    /**
     * Checks the distance from the centre of an icosphere to its surface.
     */
    @Test
    void squaredDistance_whenCentreOfIcosphere_returnsNearlyRadius() {
        final var sphere = MeshTestData.icosphere(3);
        final var surface = new MeshSurfaceDistance(sphere.getCoordinates(), sphere.getIndices());

        final var result = Math.sqrt(surface.squaredDistance(0.0, 0.0, 0.0));

        assertTrue(result > 0.99 && result <= 1.0);
    }

    /**
     * Compares the distances computed by the tree with those computed with every triangle.
     *
     * @param coordinates vertex coordinates.
     * @param indices     triangle indices.
     * @param random      generator of the query points.
     */
    private static void assertMatchesBruteForce(
            final double[] coordinates, final int[] indices, final Random random) {
        final var surface = new MeshSurfaceDistance(coordinates, indices);
        final var corners = new double[indices.length * 3];
        for (var i = 0; i < indices.length; i++) {
            System.arraycopy(coordinates, 3 * indices[i], corners, 3 * i, 3);
        }

        for (var i = 0; i < POINTS; i++) {
            final var x = 2.0 * random.nextDouble() - 0.5;
            final var y = 2.0 * random.nextDouble() - 0.5;
            final var z = 2.0 * random.nextDouble() - 0.5;
            var expected = Double.POSITIVE_INFINITY;
            for (var offset = 0; offset < corners.length; offset += TriangleDistance.VALUES_PER_TRIANGLE) {
                expected = Math.min(expected, TriangleDistance.squaredDistance(x, y, z, corners, offset));
            }

            assertEquals(expected, surface.squaredDistance(x, y, z));
        }
    }
}
