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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Tests {@link CreaseNormals}.
 */
class CreaseNormalsTest {

    /**
     * Tolerance of comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-15;

    /**
     * Crease angle used in most tests, in degrees.
     */
    private static final double CREASE_DEGREES = 30.0;

    /**
     * Checks that two normals forming an angle not larger than the crease angle receive the same average.
     *
     * @param degrees angle between the normals.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1e-7, 10.0, CREASE_DEGREES})
    void average_whenAngleNotLargerThanCrease_joinsNormals(final double degrees) {
        final var normals = concatenate(planar(0.0), planar(degrees));

        average(normals, CREASE_DEGREES);

        final var expected = planar(degrees / 2.0);
        assertArrayEquals(concatenate(expected, expected), normals, ABSOLUTE_ERROR);
        assertArrayEquals(Arrays.copyOfRange(normals, 0, 3), Arrays.copyOfRange(normals, 3, 6));
    }

    /**
     * Checks that two normals forming an angle larger than the crease angle do not change.
     *
     * @param degrees angle between the normals.
     */
    @ParameterizedTest
    @ValueSource(doubles = {CREASE_DEGREES + 1e-7, 90.0, 180.0})
    void average_whenAngleLargerThanCrease_keepsNormals(final double degrees) {
        final var normals = concatenate(planar(0.0), planar(degrees));
        final var expected = normals.clone();

        average(normals, CREASE_DEGREES);

        assertArrayEquals(expected, normals);
    }

    /**
     * Checks that a crease angle of zero still joins normals having the same direction.
     */
    @Test
    void average_whenCreaseAngleIsZeroAndSameDirection_joinsNormals() {
        final var normals = new double[]{0, 0, 1, 0, 0, 5};

        average(normals, 0.0);

        assertArrayEquals(new double[]{0, 0, 1, 0, 0, 1}, normals);
    }

    /**
     * Checks that a chain of angles joins normals forming an angle larger than the crease angle.
     */
    @Test
    void average_whenChainOfAngles_joinsAllNormals() {
        final var normals = concatenate(planar(0.0), planar(50.0), planar(25.0));

        average(normals, CREASE_DEGREES);

        final var expected = planar(25.0);
        assertArrayEquals(concatenate(expected, expected, expected), normals, ABSOLUTE_ERROR);
    }

    /**
     * Checks that the average is weighted, adding the weights of repeated normals.
     */
    @Test
    void average_whenWeights_returnsWeightedAverage() {
        final var normals = new double[]{1, 0, 0, 0, 1, 0, 1, 0, 0};

        CreaseNormals.average(normals, new int[3], used(3), new double[]{1.0, 4.0, 2.0}, Math.PI / 2.0);

        final var expected = new double[]{0.6, 0.8, 0.0};
        assertArrayEquals(concatenate(expected, expected, expected), normals, ABSOLUTE_ERROR);
    }

    /**
     * Checks that zero and non-finite normals join nothing and do not change.
     */
    @Test
    void average_whenZeroOrNonFiniteNormals_keepsThem() {
        final var normals = concatenate(planar(0.0), new double[]{0, 0, 0},
                new double[]{Double.NaN, 0, 0}, new double[]{0, Double.POSITIVE_INFINITY, 0}, planar(20.0));

        average(normals, Math.toDegrees(Math.PI));

        final var expected = planar(10.0);
        assertArrayEquals(concatenate(expected, new double[]{0, 0, 0}, new double[]{Double.NaN, 0, 0},
                new double[]{0, Double.POSITIVE_INFINITY, 0}, expected), normals, ABSOLUTE_ERROR);
    }

    /**
     * Checks that opposite normals joined with a crease angle of PI cancel out and do not change.
     */
    @Test
    void average_whenOppositeNormalsCancelOut_keepsNormals() {
        final var normals = concatenate(planar(10.0), planar(190.0));
        final var expected = normals.clone();

        CreaseNormals.average(normals, new int[2], used(2), weights(2), Math.PI);

        assertArrayEquals(expected, normals);
    }

    /**
     * Checks that opposite normals with different weights are averaged with a crease angle of PI.
     */
    @Test
    void average_whenOppositeNormalsWithDifferentWeights_returnsHeaviestNormal() {
        final var normals = new double[]{0, 0, 1, 0, 0, -1};

        CreaseNormals.average(normals, new int[2], used(2), new double[]{1.0, 2.0}, Math.PI);

        assertArrayEquals(new double[]{0, 0, -1, 0, 0, -1}, normals);
    }

    /**
     * Checks that normals do not change when all weights are zero.
     */
    @Test
    void average_whenZeroWeights_keepsNormals() {
        final var normals = concatenate(planar(0.0), planar(10.0));
        final var expected = normals.clone();

        CreaseNormals.average(normals, new int[2], used(2), new double[2], Math.PI);

        assertArrayEquals(expected, normals);
    }

    /**
     * Checks that a set of equal normals keeps exactly its values, even if they are not unit length.
     */
    @Test
    void average_whenEqualNormals_keepsTheirBits() {
        final var normals = new double[]{0.1, 0.2, 0.3, 0.1, 0.2, 0.3, 0.1, 0.2, 0.3};
        final var expected = normals.clone();

        average(normals, CREASE_DEGREES);

        assertArrayEquals(expected, normals);
    }

    /**
     * Checks that normals that are not unit length, even very large or small ones, are normalized before averaging.
     *
     * @param length length of the first normal.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1e-200, 3.0, 1e200})
    void average_whenNormalsNotUnitLength_averagesDirections(final double length) {
        final var normals = new double[]{length, 0, 0, 0, 2.0, 0};

        average(normals, 90.0);

        final var expected = planar(45.0);
        assertArrayEquals(concatenate(expected, expected), normals, ABSOLUTE_ERROR);
    }

    /**
     * Checks that unused vertices neither change nor contribute to averages.
     */
    @Test
    void average_whenUnusedVertices_ignoresThem() {
        final var normals = concatenate(planar(0.0), planar(20.0), planar(10.0));

        CreaseNormals.average(normals, new int[3], new boolean[]{true, false, true}, weights(3),
                Math.toRadians(CREASE_DEGREES));

        assertArrayEquals(concatenate(planar(5.0), planar(20.0), planar(5.0)), normals, ABSOLUTE_ERROR);
    }

    /**
     * Checks that normals at different positions are not joined.
     */
    @Test
    void average_whenDifferentPositions_averagesEachPosition() {
        final var normals = concatenate(planar(0.0), planar(4.0), planar(10.0), planar(20.0));

        CreaseNormals.average(normals, new int[]{0, 1, 0, 1}, used(4), weights(4),
                Math.toRadians(CREASE_DEGREES));

        assertArrayEquals(concatenate(planar(5.0), planar(12.0), planar(5.0), planar(12.0)), normals,
                ABSOLUTE_ERROR);
    }

    /**
     * Checks that the result does not depend on the order of the vertices.
     */
    @Test
    void average_whenVerticesAreReordered_returnsSameNormals() {
        final var degrees = new double[]{0.0, 25.0, 100.0, 50.0, 120.0, 25.0};
        final var weights = new double[]{0.3, 0.7, 1.1, 1.3, 1.7, 1.9};
        final var order = new int[]{4, 2, 5, 3, 0, 1};
        final var normals = new double[3 * degrees.length];
        final var reordered = new double[3 * degrees.length];
        final var reorderedWeights = new double[degrees.length];
        for (var i = 0; i < degrees.length; i++) {
            System.arraycopy(planar(degrees[i]), 0, normals, 3 * i, 3);
            System.arraycopy(planar(degrees[order[i]]), 0, reordered, 3 * i, 3);
            reorderedWeights[i] = weights[order[i]];
        }

        CreaseNormals.average(normals, new int[degrees.length], used(degrees.length), weights,
                Math.toRadians(CREASE_DEGREES));
        CreaseNormals.average(reordered, new int[degrees.length], used(degrees.length), reorderedWeights,
                Math.toRadians(CREASE_DEGREES));

        for (var i = 0; i < degrees.length; i++) {
            assertArrayEquals(Arrays.copyOfRange(normals, 3 * order[i], 3 * order[i] + 3),
                    Arrays.copyOfRange(reordered, 3 * i, 3 * i + 3), ABSOLUTE_ERROR);
        }
    }

    /**
     * Averages the normals of used vertices at a single position having equal weights.
     *
     * @param normals       normals to average.
     * @param creaseDegrees crease angle in degrees.
     */
    private static void average(final double[] normals, final double creaseDegrees) {
        final var vertices = normals.length / 3;
        CreaseNormals.average(normals, new int[vertices], used(vertices), weights(vertices),
                Math.toRadians(creaseDegrees));
    }

    /**
     * Creates a unit normal on the plane z = 0.
     *
     * @param degrees angle with the x axis.
     * @return coordinates of the normal.
     */
    private static double[] planar(final double degrees) {
        final var radians = Math.toRadians(degrees);
        return new double[]{Math.cos(radians), Math.sin(radians), 0.0};
    }

    /**
     * Concatenates arrays.
     *
     * @param arrays arrays to concatenate.
     * @return concatenation of the arrays.
     */
    private static double[] concatenate(final double[]... arrays) {
        return Arrays.stream(arrays).flatMapToDouble(Arrays::stream).toArray();
    }

    /**
     * Marks all vertices as used.
     *
     * @param vertices number of vertices.
     * @return flags of the vertices.
     */
    private static boolean[] used(final int vertices) {
        final var used = new boolean[vertices];
        Arrays.fill(used, true);
        return used;
    }

    /**
     * Gives the same weight to all vertices.
     *
     * @param vertices number of vertices.
     * @return weights of the vertices.
     */
    private static double[] weights(final int vertices) {
        final var weights = new double[vertices];
        Arrays.fill(weights, 1.0);
        return weights;
    }
}
