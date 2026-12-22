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

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Tests {@link TriangleDistance}.
 */
class TriangleDistanceTest {

    /**
     * Tolerance of comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Right triangle on the plane z = 0.
     */
    private static final double[] TRIANGLE = {0, 0, 0, 2, 0, 0, 0, 2, 0};

    /**
     * Height of the thinnest sliver.
     */
    private static final double SLIVER_HEIGHT = 1e-9;

    /**
     * Checks every Voronoi region of a triangle, on and off its plane, for the three rotations of its corners.
     *
     * @param x        x coordinate of the point.
     * @param y        y coordinate of the point.
     * @param z        z coordinate of the point.
     * @param expected expected squared distance.
     */
    @ParameterizedTest
    @CsvSource({
            "-1, -1, 0, 2", "-1, -1, 3, 11", "3, -0.5, 0, 1.25", "3, -0.5, 2, 5.25", "-0.5, 3, 0, 1.25",
            "1, -1, 0, 1", "1, -1, 2, 5", "-1, 1, 0, 1", "-1, 1, 2, 5", "2, 2, 0, 2", "2, 2, 1, 3",
            "0.5, 0.5, 0, 0", "0.5, 0.5, -3, 9", "0, 0, 0, 0", "1, 0, 0, 0", "1, 1, 0, 0"
    })
    void squaredDistance_whenPointInAnyRegion_returnsExpectedDistance(
            final double x, final double y, final double z, final double expected) {
        for (var rotation = 0; rotation < 3; rotation++) {
            assertEquals(expected, TriangleDistance.squaredDistance(x, y, z, rotate(TRIANGLE, rotation), 0),
                    ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that the triangle is read at the provided position of the array.
     */
    @Test
    void squaredDistance_whenOffset_readsTriangleAtOffset() {
        final var triangles = new double[2 * TriangleDistance.VALUES_PER_TRIANGLE];
        System.arraycopy(TRIANGLE, 0, triangles, TriangleDistance.VALUES_PER_TRIANGLE, TRIANGLE.length);

        assertEquals(9.0, TriangleDistance.squaredDistance(0.5, 0.5, 3.0, triangles,
                TriangleDistance.VALUES_PER_TRIANGLE), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the distance to the interior of a tilted sliver is exact.
     *
     * @param height height of the sliver.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1e-3, 1e-6, SLIVER_HEIGHT})
    void squaredDistance_whenAboveSliver_returnsDistanceToPlane(final double height) {
        // sliver on the plane spanned by (0.6, 0.8, 0) and (0, 0, 1), with normal (0.8, -0.6, 0)
        final var sliver = new double[]{0, 0, 0, 0.6, 0.8, 0, 0.3, 0.4, height};
        final var offset = 1e-7;
        final var x = 0.3 + 0.8 * offset;
        final var y = 0.4 - 0.6 * offset;

        for (var rotation = 0; rotation < 3; rotation++) {
            final var result = TriangleDistance.squaredDistance(x, y, height / 2.0, rotate(sliver, rotation), 0);

            assertEquals(offset, Math.sqrt(result), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that a point beside a sliver is not measured to its plane.
     */
    @Test
    void squaredDistance_whenOutsideSliver_returnsDistanceToSide() {
        final var sliver = new double[]{0, 0, 0, 1, 0, 0, 0.5, SLIVER_HEIGHT, 0};

        for (var rotation = 0; rotation < 3; rotation++) {
            assertEquals(1.0, TriangleDistance.squaredDistance(0.5, -1.0, 0.0, rotate(sliver, rotation), 0),
                    ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that a triangle reduced to a point measures the distance to the point.
     */
    @Test
    void squaredDistance_whenTriangleIsPoint_returnsDistanceToPoint() {
        final var point = new double[]{1, 1, 1, 1, 1, 1, 1, 1, 1};

        assertEquals(3.0, TriangleDistance.squaredDistance(0.0, 0.0, 0.0, point, 0), ABSOLUTE_ERROR);
    }

    /**
     * Checks that triangles reduced to a segment measure the distance to the segment, whichever corners coincide.
     *
     * @param middle position of the third corner along the segment, from 0 to 2.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, 1.0, 2.0})
    void squaredDistance_whenTriangleIsSegment_returnsDistanceToSegment(final double middle) {
        final var segment = new double[]{0, 0, 0, 2, 0, 0, middle, 0, 0};

        for (var rotation = 0; rotation < 3; rotation++) {
            final var rotated = rotate(segment, rotation);

            assertEquals(4.0, TriangleDistance.squaredDistance(0.5, 2.0, 0.0, rotated, 0), ABSOLUTE_ERROR);
            assertEquals(1.0, TriangleDistance.squaredDistance(3.0, 0.0, 0.0, rotated, 0), ABSOLUTE_ERROR);
            assertEquals(2.0, TriangleDistance.squaredDistance(-1.0, 0.0, 1.0, rotated, 0), ABSOLUTE_ERROR);
        }
    }

    /**
     * Cyclically rotates the corners of a triangle.
     *
     * @param triangle corners of the triangle.
     * @param rotation number of corners to rotate.
     * @return rotated triangle.
     */
    private static double[] rotate(final double[] triangle, final int rotation) {
        final var result = new double[triangle.length];
        for (var i = 0; i < triangle.length; i++) {
            result[i] = triangle[(i + 3 * rotation) % triangle.length];
        }
        return result;
    }
}
