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
package com.irurueta.geometry;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DelaunayEngineND}.
 */
class DelaunayEngineNDTest {

    private static final long SEED = 123456789L;

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, DelaunayEngineND.MIN_DIMENSIONS);
        assertEquals(8, DelaunayEngineND.MAX_DIMENSIONS);
        assertTrue(DelaunayEngineND.FUZZ > 0.0);
        assertTrue(DelaunayEngineND.BIG_SCALE > 1.0);
        assertTrue(DelaunayEngineND.FUZZ_ATTEMPTS > 0);
    }

    @Test
    void constructor_whenDimensionsBelowMinimum_throwsIllegalArgumentException() {
        final var coordinates = new double[]{0.0, 1.0};

        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngineND(coordinates, 2, 1));
    }

    @Test
    void constructor_whenDimensionsAboveMaximum_throwsIllegalArgumentException() {
        final var coordinates = new double[9 * 10];

        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngineND(coordinates, 10, 9));
    }

    @Test
    void constructor_whenLengthDoesNotMatch_throwsIllegalArgumentException() {
        final var coordinates = new double[5];

        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngineND(coordinates, 3, 2));
        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngineND(coordinates, -1, 2));
    }

    @Test
    void constructor_whenNoPoints_throwsTriangulatorException() {
        final var coordinates = new double[0];

        assertThrows(TriangulatorException.class, () -> new DelaunayEngineND(coordinates, 0, 3));
    }

    @Test
    void constructor_whenNonFiniteCoordinate_throwsIllegalArgumentException() {
        final var coordinates = new double[]{0.0, 0.0, 1.0, 0.0, Double.NaN, 1.0};

        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngineND(coordinates, 3, 2));
    }

    @Test
    void constructor_whenAnySupportedDimension_triangulatesAndReportsDimensions() throws TriangulatorException {
        for (var d = DelaunayEngineND.MIN_DIMENSIONS; d <= DelaunayEngineND.MAX_DIMENSIONS; d++) {
            final var n = d + 3;
            final var coordinates = randomPoints(d, n, new Random(SEED + d));

            final var engine = new DelaunayEngineND(coordinates, n, d);

            assertEquals(d, engine.getDimensions());
            assertTrue(countResultSimplices(engine) > 0);
            checkConsistency(engine, n);
        }
    }

    @Test
    void constructor_whenCalled_doesNotModifyCoordinates() throws TriangulatorException {
        final var d = 3;
        final var coordinates = randomPoints(d, 20, new Random(SEED));
        final var copy = coordinates.clone();

        new DelaunayEngineND(coordinates, 20, d);

        assertArrayEquals(copy, coordinates, 0.0);
    }

    @Test
    void orient_whenAliveSimplices_returnsPositive() throws TriangulatorException {
        for (var d = 2; d <= 5; d++) {
            final var n = 30;
            final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED + d)), n, d);

            for (var s = 0; s < engine.getTreeSize(); s++) {
                if (engine.isAlive(s)) {
                    assertEquals(1, engine.orient(s));
                }
            }
        }
    }

    @Test
    void orient_whenSingleUnitSimplex_isPositiveAndMatchesDeterminantSign() throws TriangulatorException {
        for (var d = 2; d <= 4; d++) {
            final var coordinates = new double[(d + 1) * d];
            for (var i = 0; i < d; i++) {
                coordinates[(i + 1) * d + i] = 1.0;
            }

            final var engine = new DelaunayEngineND(coordinates, d + 1, d);

            var count = 0;
            for (var s = 0; s < engine.getTreeSize(); s++) {
                if (engine.isResultSimplex(s)) {
                    count++;
                    assertEquals(1, engine.orient(s));
                }
            }
            assertEquals(1, count);
        }
    }

    @Test
    void inSphere_whenQueryIsSimplexVertex_returnsZero() throws TriangulatorException {
        for (var d = 2; d <= 5; d++) {
            final var n = 20;
            final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED + d)), n, d);

            for (var s = 0; s < engine.getTreeSize(); s++) {
                if (!engine.isAlive(s)) {
                    continue;
                }
                for (var i = 0; i <= d; i++) {
                    assertEquals(0, engine.inSphere(s, engine.getVertex(s, i)));
                }
            }
        }
    }

    @Test
    void inSphere_whenSuperSimplexVertexAndResultSimplex_returnsNegative() throws TriangulatorException {
        final var d = 3;
        final var n = 20;
        final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED)), n, d);

        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (engine.isResultSimplex(s)) {
                for (var p = n; p < n + d + 1; p++) {
                    assertEquals(-1, engine.inSphere(s, p));
                }
            }
        }
    }

    @Test
    void inSphere_whenRandomPoints_hasEmptyCircumspheres() throws TriangulatorException {
        for (var d = 2; d <= 5; d++) {
            final var n = d == 5 ? 25 : 40;
            final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED + d)), n, d);

            for (var s = 0; s < engine.getTreeSize(); s++) {
                if (!engine.isAlive(s)) {
                    continue;
                }
                for (var p = 0; p < n; p++) {
                    assertTrue(engine.inSphere(s, p) <= 0);
                }
            }
        }
    }

    @Test
    void neighbours_whenRandomPoints_areMutualAndShareFacets() throws TriangulatorException {
        for (var d = 2; d <= 6; d++) {
            final var n = 25;
            final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED + d)), n, d);

            checkConsistency(engine, n);
        }
    }

    @Test
    void predicates_whenTwoDimensions_agreeWithInCircle() throws TriangulatorException {
        final var n = 50;
        final var coordinates = randomPoints(2, n, new Random(SEED));
        final var engine = new DelaunayEngineND(coordinates, n, 2);

        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (!engine.isResultSimplex(s)) {
                continue;
            }
            final var a = engine.getVertex(s, 0);
            final var b = engine.getVertex(s, 1);
            final var c = engine.getVertex(s, 2);
            for (var p = 0; p < n; p++) {
                final var expected = Math.signum(DelaunayEngine.inCircle(
                        coordinates[2 * a], coordinates[2 * a + 1], coordinates[2 * b], coordinates[2 * b + 1],
                        coordinates[2 * c], coordinates[2 * c + 1], coordinates[2 * p], coordinates[2 * p + 1]));
                if (p != a && p != b && p != c) {
                    assertEquals((int) expected, engine.inSphere(s, p));
                }
            }
        }
    }

    @Test
    void predicates_whenThreeDimensions_agreeWithEngine3D() throws TriangulatorException {
        final var n = 50;
        final var coordinates = randomPoints(3, n, new Random(SEED));
        final var engine = new DelaunayEngineND(coordinates, n, 3);

        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (!engine.isResultSimplex(s)) {
                continue;
            }
            final var v = new int[4];
            for (var i = 0; i < 4; i++) {
                v[i] = engine.getVertex(s, i);
            }
            final var orient = DelaunayEngine3D.orient3D(
                    coordinates[3 * v[0]], coordinates[3 * v[0] + 1], coordinates[3 * v[0] + 2],
                    coordinates[3 * v[1]], coordinates[3 * v[1] + 1], coordinates[3 * v[1] + 2],
                    coordinates[3 * v[2]], coordinates[3 * v[2] + 1], coordinates[3 * v[2] + 2],
                    coordinates[3 * v[3]], coordinates[3 * v[3] + 1], coordinates[3 * v[3] + 2]);
            assertTrue(orient > 0.0);
            for (var p = 0; p < n; p++) {
                if (p == v[0] || p == v[1] || p == v[2] || p == v[3]) {
                    continue;
                }
                final var expected = DelaunayEngine3D.inSphere(
                        coordinates[3 * v[0]], coordinates[3 * v[0] + 1], coordinates[3 * v[0] + 2],
                        coordinates[3 * v[1]], coordinates[3 * v[1] + 1], coordinates[3 * v[1] + 2],
                        coordinates[3 * v[2]], coordinates[3 * v[2] + 1], coordinates[3 * v[2] + 2],
                        coordinates[3 * v[3]], coordinates[3 * v[3] + 1], coordinates[3 * v[3] + 2],
                        coordinates[3 * p], coordinates[3 * p + 1], coordinates[3 * p + 2]);
                assertEquals((int) Math.signum(expected), engine.inSphere(s, p));
            }
        }
    }

    @Test
    void constructor_whenSameInput_isDeterministic() throws TriangulatorException {
        final var d = 4;
        final var n = 30;
        final var coordinates = randomPoints(d, n, new Random(SEED));

        final var first = new DelaunayEngineND(coordinates, n, d);
        final var second = new DelaunayEngineND(coordinates, n, d);

        assertEquals(first.getTreeSize(), second.getTreeSize());
        for (var s = 0; s < first.getTreeSize(); s++) {
            assertEquals(first.isAlive(s), second.isAlive(s));
            for (var i = 0; i <= d; i++) {
                assertEquals(first.getVertex(s, i), second.getVertex(s, i));
                assertEquals(first.getNeighbor(s, i), second.getNeighbor(s, i));
            }
        }
    }

    @Test
    void constructor_whenDuplicatePoints_triangulatesWithFuzzing() throws TriangulatorException {
        for (var d = 2; d <= 3; d++) {
            final var base = 15;
            final var points = randomPoints(d, base, new Random(SEED + d));
            final var coordinates = Arrays.copyOf(points, (base + 3) * d);
            for (var k = 0; k < 3; k++) {
                System.arraycopy(points, k * d, coordinates, (base + k) * d, d);
            }

            final var engine = new DelaunayEngineND(coordinates, base + 3, d);

            checkConsistency(engine, base + 3);
        }
    }

    @Test
    void constructor_whenCosphericalGrids_triangulates() throws TriangulatorException {
        for (var d = 2; d <= 4; d++) {
            final var side = d == 2 ? 5 : 3;
            final var list = new ArrayList<double[]>();
            final var count = (int) Math.pow(side, d);
            for (var idx = 0; idx < count; idx++) {
                final var p = new double[d];
                var rest = idx;
                for (var j = 0; j < d; j++) {
                    p[j] = rest % side;
                    rest /= side;
                }
                list.add(p);
            }
            final var coordinates = new double[count * d];
            for (var i = 0; i < count; i++) {
                System.arraycopy(list.get(i), 0, coordinates, i * d, d);
            }

            final var engine = new DelaunayEngineND(coordinates, count, d);

            assertTrue(countResultSimplices(engine) > 0);
            checkConsistency(engine, count);
        }
    }

    @Test
    void constructor_whenMaximumDimension_triangulates() throws TriangulatorException {
        final var d = DelaunayEngineND.MAX_DIMENSIONS;
        final var n = d + 2;
        final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED)), n, d);

        assertTrue(countResultSimplices(engine) > 0);
        checkConsistency(engine, n);
    }

    @Test
    void isResultSimplex_whenSuperSimplexOrRemoved_returnsFalse() throws TriangulatorException {
        final var d = 2;
        final var n = 10;
        final var engine = new DelaunayEngineND(randomPoints(d, n, new Random(SEED)), n, d);

        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (!engine.isAlive(s)) {
                assertFalse(engine.isResultSimplex(s));
            }
            if (engine.isAlive(s) && !engine.isResultSimplex(s)) {
                var hasSuper = false;
                for (var i = 0; i <= d; i++) {
                    hasSuper |= engine.getVertex(s, i) >= n;
                }
                assertTrue(hasSuper);
            }
        }
    }

    /**
     * Generates random points in (-1, 1) plus the two corners (-1, ..., -1) and (1, ..., 1) so that the bounding
     * box is centred at the origin and coordinates are not modified by the engine.
     */
    private static double[] randomPoints(final int d, final int n, final Random random) {
        final var result = new double[n * d];
        for (var i = 0; i < n; i++) {
            for (var j = 0; j < d; j++) {
                result[i * d + j] = 2.0 * random.nextDouble() - 1.0;
            }
        }
        Arrays.fill(result, 0, d, -1.0);
        Arrays.fill(result, d, 2 * d, 1.0);
        return result;
    }

    private static int countResultSimplices(final DelaunayEngineND engine) {
        var count = 0;
        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (engine.isResultSimplex(s)) {
                count++;
            }
        }
        return count;
    }

    private static void checkConsistency(final DelaunayEngineND engine, final int npts) {
        final var d = engine.getDimensions();
        for (var s = 0; s < engine.getTreeSize(); s++) {
            if (!engine.isAlive(s)) {
                continue;
            }
            assertEquals(1, engine.orient(s));
            for (var i = 0; i <= d; i++) {
                final var facet = facetOf(engine, s, i);
                final var n = engine.getNeighbor(s, i);
                if (n < 0) {
                    assertTrue(Arrays.stream(facet).allMatch(v -> v >= npts));
                    continue;
                }
                assertTrue(engine.isAlive(n));
                var found = false;
                for (var k = 0; k <= d; k++) {
                    if (engine.getNeighbor(n, k) == s) {
                        assertArrayEquals(facet, facetOf(engine, n, k));
                        found = true;
                    }
                }
                assertTrue(found);
            }
        }
    }

    private static int[] facetOf(final DelaunayEngineND engine, final int s, final int opposite) {
        final var d = engine.getDimensions();
        final var facet = new int[d];
        var k = 0;
        for (var i = 0; i <= d; i++) {
            if (i != opposite) {
                facet[k++] = engine.getVertex(s, i);
            }
        }
        Arrays.sort(facet);
        return facet;
    }
}
