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

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DelaunayEngine3D}.
 */
class DelaunayEngine3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final int FACES = 4;

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertTrue(DelaunayEngine3D.FUZZ > 0.0);
        assertTrue(DelaunayEngine3D.BIG_SCALE > 1.0);
        assertTrue(DelaunayEngine3D.FUZZ_ATTEMPTS > 0);
    }

    @Test
    void orient3D_whenUnitTetrahedron_returnsPositive() {
        assertEquals(1.0, DelaunayEngine3D.orient3D(1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0), ABSOLUTE_ERROR);
    }

    @Test
    void orient3D_whenTwoPointsSwapped_returnsNegative() {
        assertEquals(-1.0, DelaunayEngine3D.orient3D(0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0), ABSOLUTE_ERROR);
    }

    @Test
    void orient3D_whenCoplanarPoints_returnsZero() {
        assertEquals(0.0, DelaunayEngine3D.orient3D(0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0), ABSOLUTE_ERROR);
    }

    @Test
    void orient3D_whenFourthPointOnPositiveNormalSide_returnsNegative() {
        // normal of (a, b, c) is +z, d above
        assertTrue(DelaunayEngine3D.orient3D(0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1) < 0.0);
        assertTrue(DelaunayEngine3D.orient3D(0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, -1) > 0.0);
    }

    @Test
    void inSphere_whenPointInside_returnsPositive() {
        assertTrue(DelaunayEngine3D.inSphere(1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0.4, 0.4, 0.4) > 0.0);
    }

    @Test
    void inSphere_whenPointOutside_returnsNegative() {
        assertTrue(DelaunayEngine3D.inSphere(1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 2, 2, 2) < 0.0);
    }

    @Test
    void inSphere_whenPointOnSphere_returnsZero() {
        // circumsphere centre (0.5, 0.5, 0.5) contains also (1, 1, 1) and (1, 1, 0)
        assertEquals(0.0, DelaunayEngine3D.inSphere(1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1), ABSOLUTE_ERROR);
        assertEquals(0.0, DelaunayEngine3D.inSphere(1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0), ABSOLUTE_ERROR);
    }

    @Test
    void inSphere_whenTetrahedronNegativelyOriented_signIsReversed() {
        assertTrue(DelaunayEngine3D.inSphere(0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0.4, 0.4, 0.4) < 0.0);
    }

    @Test
    void constructor_whenSingleTetrahedron_createsOneResultTetrahedron() throws TriangulatorException {
        final var engine = new DelaunayEngine3D(new double[]{0, 1, 0, 0}, new double[]{0, 0, 1, 0},
                new double[]{0, 0, 0, 1});

        assertEquals(1, countResults(engine));
        assertTrue(engine.getTreeSize() > 0);
    }

    @Test
    void constructor_whenRandomPoints_satisfiesEmptyCircumsphereProperty() throws TriangulatorException {
        final var random = new Random(1234L);
        for (var iter = 0; iter < 10; iter++) {
            final var n = 30 + random.nextInt(40);
            final var x = randomArray(random, n);
            final var y = randomArray(random, n);
            final var z = randomArray(random, n);

            final var engine = new DelaunayEngine3D(x, y, z);

            assertTrue(countResults(engine) > 0);
            for (var t = 0; t < engine.getTreeSize(); t++) {
                if (!engine.isResultTetrahedron(t)) {
                    continue;
                }
                final var a = engine.getVertex(t, 0);
                final var b = engine.getVertex(t, 1);
                final var c = engine.getVertex(t, 2);
                final var d = engine.getVertex(t, 3);
                assertTrue(DelaunayEngine3D.orient3D(x[a], y[a], z[a], x[b], y[b], z[b], x[c], y[c], z[c],
                        x[d], y[d], z[d]) > 0.0);
                for (var p = 0; p < n; p++) {
                    if (p == a || p == b || p == c || p == d) {
                        continue;
                    }
                    assertTrue(DelaunayEngine3D.inSphere(x[a], y[a], z[a], x[b], y[b], z[b], x[c], y[c], z[c],
                            x[d], y[d], z[d], x[p], y[p], z[p]) <= ABSOLUTE_ERROR);
                }
            }
        }
    }

    @Test
    void getNeighbor_whenRandomPoints_internalFacesHaveMutualNeighbours() throws TriangulatorException {
        final var random = new Random(99L);
        final var n = 60;
        final var engine = new DelaunayEngine3D(randomArray(random, n), randomArray(random, n),
                randomArray(random, n));

        for (var t = 0; t < engine.getTreeSize(); t++) {
            if (!engine.isAlive(t)) {
                continue;
            }
            for (var f = 0; f < FACES; f++) {
                final var neighbour = engine.getNeighbor(t, f);
                if (neighbour < 0) {
                    assertFalse(engine.isResultTetrahedron(t));
                    continue;
                }
                assertTrue(engine.isAlive(neighbour));
                var back = -1;
                for (var g = 0; g < FACES; g++) {
                    if (engine.getNeighbor(neighbour, g) == t) {
                        back = g;
                    }
                }
                assertNotEquals(-1, back);
                // the shared face has the same three vertices
                for (var i = 0; i < FACES; i++) {
                    if (i != f) {
                        assertTrue(containsVertex(engine, neighbour, engine.getVertex(t, i)));
                    }
                }
                assertFalse(containsVertex(engine, t, engine.getVertex(neighbour, back)));
            }
        }
    }

    @Test
    void constructor_whenSameInput_isDeterministic() throws TriangulatorException {
        final var random = new Random(5L);
        final var n = 40;
        final var x = randomArray(random, n);
        final var y = randomArray(random, n);
        final var z = randomArray(random, n);

        final var engine1 = new DelaunayEngine3D(x, y, z);
        final var engine2 = new DelaunayEngine3D(x, y, z);

        assertEquals(engine1.getTreeSize(), engine2.getTreeSize());
        for (var t = 0; t < engine1.getTreeSize(); t++) {
            assertEquals(engine1.isResultTetrahedron(t), engine2.isResultTetrahedron(t));
            for (var i = 0; i < FACES; i++) {
                assertEquals(engine1.getVertex(t, i), engine2.getVertex(t, i));
                assertEquals(engine1.getNeighbor(t, i), engine2.getNeighbor(t, i));
            }
        }
    }

    @Test
    void constructor_whenCubeAndCentre_usesCentreAndKeepsVolumeBounded() throws TriangulatorException {
        final var x = new double[]{0, 1, 0, 1, 0, 1, 0, 1, 0.5};
        final var y = new double[]{0, 0, 1, 1, 0, 0, 1, 1, 0.5};
        final var z = new double[]{0, 0, 0, 0, 1, 1, 1, 1, 0.5};

        final var engine = new DelaunayEngine3D(x, y, z);

        var volume = 0.0;
        var centreUsed = false;
        for (var t = 0; t < engine.getTreeSize(); t++) {
            if (!engine.isResultTetrahedron(t)) {
                continue;
            }
            final var a = engine.getVertex(t, 0);
            final var b = engine.getVertex(t, 1);
            final var c = engine.getVertex(t, 2);
            final var d = engine.getVertex(t, 3);
            final var orientation = DelaunayEngine3D.orient3D(x[a], y[a], z[a], x[b], y[b], z[b], x[c], y[c], z[c],
                    x[d], y[d], z[d]);
            assertTrue(orientation > 0.0);
            volume += orientation / 6.0;
            centreUsed |= a == 8 || b == 8 || c == 8 || d == 8;
        }
        assertTrue(centreUsed);
        assertTrue(volume > 0.0);
        assertTrue(volume <= 1.0 + ABSOLUTE_ERROR);
    }

    @Test
    void constructor_whenDuplicateAndCosphericalPoints_fuzzesAndBuildsConsistentMesh()
            throws TriangulatorException {
        final var x = new double[]{0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0.5, 0.5};
        final var y = new double[]{0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 0.5, 0.5};
        final var z = new double[]{0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0.5, 0.5};

        final var engine = new DelaunayEngine3D(x, y, z);

        assertTrue(countResults(engine) > 0);
        for (var t = 0; t < engine.getTreeSize(); t++) {
            if (!engine.isAlive(t)) {
                continue;
            }
            for (var f = 0; f < FACES; f++) {
                final var neighbour = engine.getNeighbor(t, f);
                if (neighbour >= 0) {
                    var found = false;
                    for (var g = 0; g < FACES; g++) {
                        found |= engine.getNeighbor(neighbour, g) == t;
                    }
                    assertTrue(found);
                }
            }
        }
    }

    @Test
    void constructor_whenGridPoints_buildsMeshWithoutFailing() throws TriangulatorException {
        final var x = new double[27];
        final var y = new double[27];
        final var z = new double[27];
        var k = 0;
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                for (var l = 0; l < 3; l++) {
                    x[k] = i;
                    y[k] = j;
                    z[k] = l;
                    k++;
                }
            }
        }

        final var engine = new DelaunayEngine3D(x, y, z);

        assertTrue(countResults(engine) > 0);
    }

    @Test
    void constructor_whenAllPointsIdentical_throwsTriangulatorException() {
        final var x = new double[]{1, 1, 1, 1, 1};
        final var y = new double[]{2, 2, 2, 2, 2};
        final var z = new double[]{3, 3, 3, 3, 3};

        assertThrows(TriangulatorException.class, () -> new DelaunayEngine3D(x, y, z));
    }

    @Test
    void constructor_whenNoPoints_throwsTriangulatorException() {
        final var empty = new double[0];

        assertThrows(TriangulatorException.class, () -> new DelaunayEngine3D(empty, empty, empty));
    }

    @Test
    void constructor_whenDifferentLengths_throwsIllegalArgumentException() {
        final var x = new double[2];
        final var y = new double[3];
        final var z = new double[2];

        assertThrows(IllegalArgumentException.class, () -> new DelaunayEngine3D(x, y, z));
    }

    private static boolean containsVertex(final DelaunayEngine3D engine, final int t, final int vertex) {
        for (var i = 0; i < FACES; i++) {
            if (engine.getVertex(t, i) == vertex) {
                return true;
            }
        }
        return false;
    }

    private static int countResults(final DelaunayEngine3D engine) {
        var count = 0;
        for (var t = 0; t < engine.getTreeSize(); t++) {
            if (engine.isResultTetrahedron(t)) {
                count++;
            }
        }
        return count;
    }

    private static double[] randomArray(final Random random, final int n) {
        final var result = new double[n];
        for (var i = 0; i < n; i++) {
            result[i] = random.nextDouble() * 10.0 - 5.0;
        }
        return result;
    }
}
