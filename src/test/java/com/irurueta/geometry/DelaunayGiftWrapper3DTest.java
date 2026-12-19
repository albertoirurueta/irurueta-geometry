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

import com.irurueta.algebra.RobustPredicates;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DelaunayGiftWrapper3D}.
 */
class DelaunayGiftWrapper3DTest {

    private static final double[] HEIGHTS = {1e-3, 1e-5, 1e-7, 1e-9, 1e-11};

    private static final int[] SIZES = {5, 10, 30, 100};

    private static final int SEEDS = 2;

    private static final double ANGLE = 0.7;

    /**
     * Random nearly coplanar clouds are tetrahedralized exactly.
     */
    @Test
    void tetrahedralize_whenRandomNearlyCoplanarClouds_returnsDelaunayTetrahedralization() throws GeometryException {
        for (final var height : HEIGHTS) {
            for (final var size : SIZES) {
                for (var seed = 0; seed < SEEDS; seed++) {
                    assertTetrahedralization(randomCloud(seed, size, height));
                }
            }
        }
    }

    /**
     * Rotated random nearly coplanar clouds are tetrahedralized exactly.
     */
    @Test
    void tetrahedralize_whenRotatedRandomNearlyCoplanarClouds_returnsDelaunayTetrahedralization()
            throws GeometryException {
        for (final var height : HEIGHTS) {
            for (final var size : SIZES) {
                for (var seed = 0; seed < SEEDS; seed++) {
                    assertTetrahedralization(rotate(randomCloud(seed, size, height)));
                }
            }
        }
    }

    /**
     * A grid with alternating heights has many cospherical points.
     */
    @Test
    void tetrahedralize_whenGridWithAlternatingHeights_returnsDelaunayTetrahedralization() throws GeometryException {
        for (final var height : HEIGHTS) {
            final var points = new ArrayList<double[]>();
            for (var i = 0; i < 5; i++) {
                for (var j = 0; j < 5; j++) {
                    points.add(new double[]{i / 4.0, j / 4.0, ((i + j) % 2) * height});
                }
            }
            assertTetrahedralization(points);
            assertTetrahedralization(rotate(points));
        }
    }

    /**
     * Two parallel layers of points on a regular grid have many cospherical points.
     */
    @Test
    void tetrahedralize_whenTwoParallelLayers_returnsDelaunayTetrahedralization() throws GeometryException {
        for (final var height : HEIGHTS) {
            final var points = new ArrayList<double[]>();
            for (var layer = 0; layer < 2; layer++) {
                for (var i = 0; i < 4; i++) {
                    for (var j = 0; j < 4; j++) {
                        points.add(new double[]{i, j, layer * height});
                    }
                }
            }
            assertTetrahedralization(points);
            assertTetrahedralization(rotate(points));
        }
    }

    /**
     * Two parallel rings of points are cospherical.
     */
    @Test
    void tetrahedralize_whenTwoParallelRings_returnsDelaunayTetrahedralization() throws GeometryException {
        final var count = 20;
        for (final var height : HEIGHTS) {
            final var points = new ArrayList<double[]>();
            for (var layer = 0; layer < 2; layer++) {
                for (var i = 0; i < count; i++) {
                    final var angle = 2.0 * Math.PI * i / count;
                    points.add(new double[]{Math.cos(angle), Math.sin(angle), layer * height});
                }
            }
            assertTetrahedralization(points);
            assertTetrahedralization(rotate(points));
        }
    }

    /**
     * Coordinates so small or large that the products of the fast filters underflow or overflow need exact signs.
     */
    @Test
    void tetrahedralize_whenExtremeScales_returnsDelaunayTetrahedralization() throws GeometryException {
        for (final var scale : new double[]{1e-60, 1e-45, 1e45}) {
            final var points = new ArrayList<double[]>();
            for (final var p : randomCloud(1L, 20, 1e-5)) {
                points.add(new double[]{scale * p[0], scale * p[1], scale * p[2]});
            }
            assertTetrahedralization(points);
        }
    }

    /**
     * Four points give a single tetrahedron.
     */
    @Test
    void tetrahedralize_whenFourPoints_returnsSingleTetrahedron() throws GeometryException {
        final var wrapper = new DelaunayGiftWrapper3D(new double[]{0, 1, 0, 0}, new double[]{0, 0, 1, 0},
                new double[]{0, 0, 0, 1});

        final var result = wrapper.tetrahedralize();

        assertEquals(1, result.size());
        assertTetrahedralization(List.of(new double[]{0, 0, 0}, new double[]{1, 0, 0}, new double[]{0, 1, 0},
                new double[]{0, 0, 1}));
    }

    /**
     * Exactly coplanar points enclose no volume.
     */
    @Test
    void tetrahedralize_whenCoplanarPoints_throwsTriangulatorException() {
        final var wrapper = new DelaunayGiftWrapper3D(new double[]{0, 1, 0, 1, 0.5}, new double[]{0, 0, 1, 1, 0.5},
                new double[]{0, 0, 0, 0, 0});

        assertThrows(TriangulatorException.class, wrapper::tetrahedralize);
    }

    /**
     * Colinear points enclose no volume.
     */
    @Test
    void tetrahedralize_whenColinearPoints_throwsTriangulatorException() {
        final var wrapper = new DelaunayGiftWrapper3D(new double[]{0, 1, 2, 3, 4}, new double[]{0, 1, 2, 3, 4},
                new double[]{0, 1, 2, 3, 4});

        assertThrows(TriangulatorException.class, wrapper::tetrahedralize);
    }

    /**
     * Less than four points enclose no volume.
     */
    @Test
    void tetrahedralize_whenLessThanFourPoints_throwsTriangulatorException() {
        final var wrapper = new DelaunayGiftWrapper3D(new double[]{0, 1, 0}, new double[]{0, 0, 1},
                new double[]{0, 0, 0});

        assertThrows(TriangulatorException.class, wrapper::tetrahedralize);
    }

    private static void assertTetrahedralization(final List<double[]> points) throws GeometryException {
        final var n = points.size();
        final var x = new double[n];
        final var y = new double[n];
        final var z = new double[n];
        for (var i = 0; i < n; i++) {
            x[i] = points.get(i)[0];
            y[i] = points.get(i)[1];
            z[i] = points.get(i)[2];
        }

        final var tetrahedra = new DelaunayGiftWrapper3D(x, y, z).tetrahedralize();

        assertTrue(!tetrahedra.isEmpty());
        final var faces = new HashMap<List<Integer>, List<int[]>>();
        for (final var tetrahedron : tetrahedra) {
            assertTrue(orientSign(points, tetrahedron[0], tetrahedron[1], tetrahedron[2], tetrahedron[3]) > 0,
                    "tetrahedron not positively oriented");
            final var simplex = new double[12];
            for (var i = 0; i < 4; i++) {
                System.arraycopy(points.get(tetrahedron[i]), 0, simplex, 3 * i, 3);
            }
            for (var p = 0; p < n; p++) {
                if (p != tetrahedron[0] && p != tetrahedron[1] && p != tetrahedron[2] && p != tetrahedron[3]) {
                    assertTrue(RobustPredicates.inSphereSign(simplex, points.get(p), 3) <= 0,
                            "point strictly inside a circumsphere");
                }
            }
            for (var f = 0; f < 4; f++) {
                final var face = new ArrayList<Integer>();
                for (var i = 0; i < 4; i++) {
                    if (i != f) {
                        face.add(tetrahedron[i]);
                    }
                }
                face.sort(null);
                final var owners = faces.computeIfAbsent(face, k -> new ArrayList<>());
                owners.add(new int[]{tetrahedron[f], face.get(0), face.get(1), face.get(2)});
            }
        }

        for (final var owners : faces.values()) {
            assertTrue(owners.size() <= 2, "face shared by more than two tetrahedra");
            if (owners.size() == 1) {
                final var owner = owners.get(0);
                final var inside = orientSign(points, owner[1], owner[2], owner[3], owner[0]);
                for (var p = 0; p < n; p++) {
                    final var side = orientSign(points, owner[1], owner[2], owner[3], p);
                    assertTrue(side * inside >= 0, "point strictly outside of a boundary face");
                }
            }
        }
    }

    private static int orientSign(final List<double[]> points, final int a, final int b, final int c, final int d) {
        final var buffer = new double[12];
        final var indices = new int[]{a, b, c, d};
        for (var i = 0; i < 4; i++) {
            System.arraycopy(points.get(indices[i]), 0, buffer, 3 * i, 3);
        }
        return RobustPredicates.orientSign(buffer, 3);
    }

    private static List<double[]> randomCloud(final long seed, final int size, final double height) {
        final var random = new Random(seed);
        final var points = new ArrayList<double[]>(size);
        for (var i = 0; i < size; i++) {
            points.add(new double[]{random.nextDouble(), random.nextDouble(), height * random.nextDouble()});
        }
        return points;
    }

    private static List<double[]> rotate(final List<double[]> points) {
        final var sin = Math.sin(ANGLE);
        final var cos = Math.cos(ANGLE);
        final var result = new ArrayList<double[]>(points.size());
        for (final var p : points) {
            final var y = cos * p[1] - sin * p[2];
            final var z = sin * p[1] + cos * p[2];
            result.add(new double[]{cos * p[0] - sin * z, y, sin * p[0] + cos * z});
        }
        return result;
    }
}
