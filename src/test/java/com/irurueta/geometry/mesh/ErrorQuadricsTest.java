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
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

/**
 * Tests {@link ErrorQuadrics}.
 */
class ErrorQuadricsTest {

    /**
     * Absolute tolerance for values of order one.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Tolerance relative to the size of the compared values, for scaled and moved geometry.
     */
    private static final double RELATIVE_ERROR = 1e-9;

    /**
     * Number of vertices of the quadrics used in tests.
     */
    private static final int VERTICES = 2;

    /**
     * Length of the diagonal used to compute noise thresholds.
     */
    private static final double DIAGONAL = 10.0;

    /**
     * Unit normals of the planes used in tests: three independent directions.
     */
    private static final double[][] NORMALS = {
            {2.0 / 3.0, 2.0 / 3.0, 1.0 / 3.0},
            {-2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0},
            {0.0, -0.6, 0.8}
    };

    /**
     * Weights of the planes used in tests.
     */
    private static final double[] WEIGHTS = {0.5, 2.0, 1.25};

    /**
     * Point where the three planes intersect.
     */
    private static final double[] CORNER = {0.25, -0.5, 0.75};

    /**
     * A position different from the corner.
     */
    private static final double[] POSITION = {1.5, 0.25, -0.5};

    /**
     * Planes added to the two vertices add their weighted squared distances in the cost.
     */
    @Test
    void cost_whenPlanesAdded_returnsWeightedSumOfSquaredDistances() {
        final var quadrics = new ErrorQuadrics(VERTICES, 1.0, 2.0, 3.0);
        addPlane(quadrics, 0, 0, 1.0, 0.0);
        addPlane(quadrics, 0, 1, 1.0, 0.0);
        addPlane(quadrics, 1, 2, 1.0, 0.0);

        final var cost = quadrics.cost(0, 1, POSITION[0], POSITION[1], POSITION[2]);

        assertEquals(expectedCost(1.0, 0.0), cost, ABSOLUTE_ERROR);
    }

    /**
     * The cost at the intersection of all planes is zero and never negative.
     */
    @Test
    void cost_whenPositionIsInAllPlanes_returnsZero() {
        final var quadrics = cornerQuadrics(1.0, 0.0);

        final var cost = quadrics.cost(0, 1, CORNER[0], CORNER[1], CORNER[2]);

        assertTrue(cost >= 0.0);
        assertEquals(0.0, cost, ABSOLUTE_ERROR);
    }

    /**
     * Adding the quadric of one vertex to another one keeps the source and accumulates the target.
     */
    @Test
    void add_whenTwoVertices_accumulatesSourceIntoTarget() {
        final var quadrics = new ErrorQuadrics(VERTICES + 1, 0.0, 0.0, 0.0);
        addPlane(quadrics, 0, 0, 1.0, 0.0);
        addPlane(quadrics, 1, 1, 1.0, 0.0);
        addPlane(quadrics, 1, 2, 1.0, 0.0);
        final var expected = quadrics.cost(0, 1, POSITION[0], POSITION[1], POSITION[2]);
        final var source = quadrics.cost(1, 2, POSITION[0], POSITION[1], POSITION[2]);

        quadrics.add(0, 1);

        assertEquals(expected, quadrics.cost(0, 2, POSITION[0], POSITION[1], POSITION[2]), ABSOLUTE_ERROR);
        assertEquals(source, quadrics.cost(1, 2, POSITION[0], POSITION[1], POSITION[2]), 0.0);
    }

    /**
     * Three orthogonal planes give their intersection as the optimal position.
     */
    @Test
    void optimalPosition_whenThreeOrthogonalPlanes_returnsIntersection() {
        final var quadrics = new ErrorQuadrics(VERTICES, 0.5, 0.5, 0.5);
        quadrics.addPlane(0, 1.0, 0.0, 0.0, CORNER[0], 0.0, 0.0, WEIGHTS[0]);
        quadrics.addPlane(0, 0.0, 1.0, 0.0, 0.0, CORNER[1], 0.0, WEIGHTS[1]);
        quadrics.addPlane(1, 0.0, 0.0, 1.0, 0.0, 0.0, CORNER[2], WEIGHTS[2]);
        final var result = new double[CORNER.length];

        assertTrue(quadrics.optimalPosition(0, 1, result));

        assertArrayEquals(CORNER, result, ABSOLUTE_ERROR);
    }

    /**
     * Without any plane the optimal position is not defined.
     */
    @Test
    void optimalPosition_whenNoPlanes_returnsFalse() {
        final var quadrics = new ErrorQuadrics(VERTICES, 0.0, 0.0, 0.0);

        assertFalse(quadrics.optimalPosition(0, 1, new double[CORNER.length]));
    }

    /**
     * With a single plane the optimal position is not defined and the result is not modified.
     */
    @Test
    void optimalPosition_whenOnePlane_returnsFalseAndKeepsResult() {
        final var quadrics = new ErrorQuadrics(VERTICES, 0.0, 0.0, 0.0);
        addPlane(quadrics, 0, 0, 1.0, 0.0);
        addPlane(quadrics, 1, 0, 1.0, 0.0);
        final var result = POSITION.clone();

        assertFalse(quadrics.optimalPosition(0, 1, result));

        assertArrayEquals(POSITION, result, 0.0);
    }

    /**
     * With two planes, which only determine a line, the optimal position is not defined.
     */
    @Test
    void optimalPosition_whenTwoPlanes_returnsFalse() {
        final var quadrics = new ErrorQuadrics(VERTICES, 0.0, 0.0, 0.0);
        addPlane(quadrics, 0, 0, 1.0, 0.0);
        addPlane(quadrics, 1, 1, 1.0, 0.0);

        assertFalse(quadrics.optimalPosition(0, 1, new double[CORNER.length]));
    }

    /**
     * With parallel planes the optimal position is not defined.
     */
    @Test
    void optimalPosition_whenParallelPlanes_returnsFalse() {
        final var quadrics = new ErrorQuadrics(VERTICES, 0.0, 0.0, 0.0);
        final var normal = NORMALS[0];
        quadrics.addPlane(0, normal[0], normal[1], normal[2], CORNER[0], CORNER[1], CORNER[2], WEIGHTS[0]);
        quadrics.addPlane(1, normal[0], normal[1], normal[2], POSITION[0], POSITION[1], POSITION[2], WEIGHTS[1]);

        assertFalse(quadrics.optimalPosition(0, 1, new double[CORNER.length]));
    }

    /**
     * The noise threshold is proportional to the trace of both quadrics and to the squared diagonal.
     */
    @Test
    void noiseThreshold_whenPlanesAdded_isProportionalToTraceAndSquaredDiagonal() {
        final var quadrics = cornerQuadrics(1.0, 0.0);
        // the normals are unit vectors, hence the trace is the sum of the weights
        final var trace = WEIGHTS[0] + WEIGHTS[1] + WEIGHTS[2];
        final var expected = 1e-13 * trace * DIAGONAL * DIAGONAL;

        assertEquals(expected, quadrics.noiseThreshold(0, 1, DIAGONAL), expected * RELATIVE_ERROR);
    }

    /**
     * Costs, optimal positions and failures to define them are equivalent after scaling or moving the geometry.
     *
     * @param scale  factor applied to all coordinates; weights are areas and are scaled by its square.
     * @param offset value added to all coordinates.
     */
    @ParameterizedTest
    @CsvSource({"1e-6, 0.0", "1e6, 0.0", "1.0, 1e6", "1.0, -1e6"})
    void optimalPosition_whenScaledOrMoved_returnsEquivalentResults(final double scale, final double offset) {
        final var quadrics = cornerQuadrics(scale, offset);
        final var result = new double[CORNER.length];

        assertTrue(quadrics.optimalPosition(0, 1, result));

        for (var i = 0; i < CORNER.length; i++) {
            assertEquals(transform(CORNER[i], scale, offset), result[i], RELATIVE_ERROR * scale);
        }
        final var expected = expectedCost(scale, offset);
        final var cost = quadrics.cost(0, 1, transform(POSITION[0], scale, offset),
                transform(POSITION[1], scale, offset), transform(POSITION[2], scale, offset));
        assertEquals(expected, cost, expected * RELATIVE_ERROR);

        final var degenerate = new ErrorQuadrics(VERTICES, offset, offset, offset);
        addPlane(degenerate, 0, 0, scale, offset);
        addPlane(degenerate, 1, 1, scale, offset);
        assertFalse(degenerate.optimalPosition(0, 1, result));
    }

    /**
     * Creates the quadrics of the three test planes, split between two vertices.
     *
     * @param scale  factor applied to all coordinates.
     * @param offset value added to all coordinates, also used as centre.
     * @return the quadrics.
     */
    private static ErrorQuadrics cornerQuadrics(final double scale, final double offset) {
        final var quadrics = new ErrorQuadrics(VERTICES, offset, offset, offset);
        addPlane(quadrics, 0, 0, scale, offset);
        addPlane(quadrics, 0, 1, scale, offset);
        addPlane(quadrics, 1, 2, scale, offset);
        return quadrics;
    }

    /**
     * Adds one of the test planes, which pass through the transformed corner, to a vertex.
     *
     * @param quadrics quadrics to modify.
     * @param vertex   vertex index.
     * @param plane    index of the test plane.
     * @param scale    factor applied to all coordinates.
     * @param offset   value added to all coordinates.
     */
    private static void addPlane(final ErrorQuadrics quadrics, final int vertex, final int plane,
                                 final double scale, final double offset) {
        final var normal = NORMALS[plane];
        quadrics.addPlane(vertex, normal[0], normal[1], normal[2], transform(CORNER[0], scale, offset),
                transform(CORNER[1], scale, offset), transform(CORNER[2], scale, offset),
                WEIGHTS[plane] * scale * scale);
    }

    /**
     * Computes the weighted sum of squared distances from the transformed test position to the three test planes.
     *
     * @param scale  factor applied to all coordinates.
     * @param offset value added to all coordinates.
     * @return the expected cost.
     */
    private static double expectedCost(final double scale, final double offset) {
        var result = 0.0;
        for (var plane = 0; plane < NORMALS.length; plane++) {
            var distance = 0.0;
            for (var i = 0; i < CORNER.length; i++) {
                distance += NORMALS[plane][i]
                        * (transform(POSITION[i], scale, offset) - transform(CORNER[i], scale, offset));
            }
            result += WEIGHTS[plane] * scale * scale * distance * distance;
        }
        return result;
    }

    /**
     * Scales and moves a coordinate.
     *
     * @param value  coordinate.
     * @param scale  scale factor.
     * @param offset value to be added.
     * @return the transformed coordinate.
     */
    private static double transform(final double value, final double scale, final double offset) {
        return value * scale + offset;
    }
}
