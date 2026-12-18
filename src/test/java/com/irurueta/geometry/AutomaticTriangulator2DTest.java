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
import java.util.Collections;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class AutomaticTriangulator2DTest {

    private static final double ABSOLUTE_ERROR = 1e-8;

    @Test
    void constructor_whenCreated_getMethodReturnsAutomaticMethod() {
        final var triangulator = new AutomaticTriangulator2D();
        assertNotNull(triangulator);
        assertEquals(TriangulatorMethod.AUTOMATIC_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void triangulate_whenTriangle_returnsTriangleAsIs() throws NotEnoughVerticesException, TriangulatorException {
        final var vertices = points(0, 0, 3, 0, 1, 2);
        final var triangulator = new AutomaticTriangulator2D();

        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9});
        final var triangles = triangulator.triangulate(vertices, indices);

        assertEquals(1, triangles.size());
        assertEquals(1, indices.size());
        assertArrayEquals(new int[]{0, 1, 2}, indices.get(0));
        assertEquals(vertices.get(0), triangles.get(0).getVertex1());
        assertEquals(vertices.get(1), triangles.get(0).getVertex2());
        assertEquals(vertices.get(2), triangles.get(0).getVertex3());

        assertEquals(1, triangulator.triangulate(vertices).size());
        assertEquals(1, triangulator.triangulate(new Polygon2D(vertices)).size());
    }

    @Test
    void triangulate_whenConvexQuad_splitsAlongDiagonalMaximizingSmallestAngle() throws TriangulatorException {
        final var vertices = points(0, 0, 5, -1, 10, 0, 5, 6);
        final var triangulator = new AutomaticTriangulator2D();

        final var indices = new ArrayList<int[]>();
        final var triangles = triangulator.triangulate(vertices, indices);

        assertEquals(2, triangles.size());
        assertEquals(2, indices.size());
        assertArrayEquals(new int[]{0, 1, 3}, indices.get(0));
        assertArrayEquals(new int[]{1, 2, 3}, indices.get(1));
        assertEquals(polygonArea(vertices), totalArea(triangles), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenConvexQuadWithOtherBestDiagonal_splitsAlongDiagonalFromFirstVertex() throws TriangulatorException {
        final var vertices = points(5, -1, 10, 0, 5, 6, 0, 0);
        final var triangulator = new AutomaticTriangulator2D();

        final var indices = new ArrayList<int[]>();
        triangulator.triangulate(vertices, indices);

        assertArrayEquals(new int[]{0, 1, 2}, indices.get(0));
        assertArrayEquals(new int[]{0, 2, 3}, indices.get(1));
    }

    @Test
    void triangulate_whenConcaveQuad_splitsThroughReflexVertex() throws TriangulatorException {
        for (final var reverse : new boolean[]{false, true}) {
            final var vertices = points(0, 0, 4, 0, 1, 1, 0, 4);
            if (reverse) {
                Collections.reverse(vertices);
            }
            final var triangulator = new AutomaticTriangulator2D();

            final var indices = new ArrayList<int[]>();
            final var triangles = triangulator.triangulate(vertices, indices);

            assertEquals(2, triangles.size());
            // the reflex vertex is the one at (1, 1)
            final var reflex = reverse ? 1 : 2;
            for (final var tri : indices) {
                assertTrue(tri[0] == reflex || tri[1] == reflex || tri[2] == reflex);
            }
            assertEquals(polygonArea(vertices), totalArea(triangles), ABSOLUTE_ERROR);
        }
    }

    @Test
    void triangulate_whenDegenerateQuad_fallsThroughToGeneralRules() throws TriangulatorException {
        // two colinear consecutive vertices: not convex and 4 vertices with a degenerate diagonal triangle
        final var vertices = points(0, 0, 2, 0, 4, 0, 2, 3);
        final var triangulator = new AutomaticTriangulator2D();

        final var indices = new ArrayList<int[]>();
        final var triangles = triangulator.triangulate(vertices, indices);

        assertEquals(2, triangles.size());
        assertEquals(polygonArea(vertices), totalArea(triangles), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenConvexHexagon_matchesDelaunay() throws TriangulatorException {
        final var vertices = new ArrayList<Point2D>();
        for (var i = 0; i < 6; i++) {
            final var angle = i * Math.PI / 3.0;
            vertices.add(new InhomogeneousPoint2D(3.0 * Math.cos(angle), 3.0 * Math.sin(angle)));
        }

        final var automaticIndices = new ArrayList<int[]>();
        final var expectedIndices = new ArrayList<int[]>();
        final var triangles = new AutomaticTriangulator2D().triangulate(vertices, automaticIndices);
        final var expected = new DelaunayTriangulator2D().triangulate(vertices, expectedIndices);

        assertEquals(expected.size(), triangles.size());
        assertSameIndices(expectedIndices, automaticIndices);
    }

    @Test
    void triangulate_whenConcavePolygon_matchesConstrainedDelaunay() throws TriangulatorException {
        final var vertices = points(0, 0, 4, 0, 4, 1, 1, 1, 1, 4, 0, 4);

        final var automaticIndices = new ArrayList<int[]>();
        final var expectedIndices = new ArrayList<int[]>();
        final var triangles = new AutomaticTriangulator2D().triangulate(vertices, automaticIndices);
        final var expected = new ConstrainedDelaunayTriangulator2D().triangulate(vertices, expectedIndices);

        assertEquals(expected.size(), triangles.size());
        assertSameIndices(expectedIndices, automaticIndices);
        assertEquals(polygonArea(vertices), totalArea(triangles), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenSelfIntersectingPolygon_throwsTriangulatorException() {
        // self-intersecting polygon rejected by both the constrained method and ear clipping
        final var vertices = points(1, 1, 3, 1, 3, 2, 2, 0, 1, 3, 2, 2);
        assertThrows(TriangulatorException.class, () -> new ConstrainedDelaunayTriangulator2D().triangulate(vertices));
        assertThrows(TriangulatorException.class, () -> new VanGoghTriangulator2D().triangulate(vertices));

        final var triangulator = new AutomaticTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenConvexPolygonIsTooThinForAnyMethod_throwsTriangulatorException() {
        // strictly convex, but so thin that both the Delaunay method and its ear clipping fallback reject it
        final var c = 0.8e-12;
        final var vertices = points(0, 0, 1, c, 2, 4 * c, 3, 9 * c, 4, 16 * c);
        assertTrue(Polygon2D.isConvex(vertices, DelaunayTriangulator2D.RELATIVE_TOLERANCE));
        assertThrows(TriangulatorException.class, () -> new DelaunayTriangulator2D().triangulate(vertices));

        final var triangulator = new AutomaticTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenAllMethodsFail_throwsTriangulatorException() {
        final var vertices = points(0, 0, 1, 0, 2, 0, 3, 0, 4, 0);
        final var triangulator = new AutomaticTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenLessThanThreeVertices_throwsTriangulatorException() {
        final var vertices = points(0, 0, 1, 0);
        final var triangulator = new AutomaticTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices, null));
    }

    @Test
    void triangulate_whenIndicesIsNull_doesNotStoreIndices() throws TriangulatorException {
        final var vertices = points(0, 0, 4, 0, 4, 1, 1, 1, 1, 4, 0, 4);
        final var triangles = new AutomaticTriangulator2D().triangulate(vertices, null);
        assertEquals(4, triangles.size());
    }

    @Test
    void triangulate_whenIndicesArePrefilled_clearsThemFirst() throws TriangulatorException {
        final var vertices = points(0, 0, 4, 0, 4, 1, 1, 1, 1, 4, 0, 4);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{7, 7, 7});

        final var triangles = new AutomaticTriangulator2D().triangulate(vertices, indices);

        assertEquals(triangles.size(), indices.size());
        for (var i = 0; i < triangles.size(); i++) {
            final var tri = indices.get(i);
            assertEquals(vertices.get(tri[0]), triangles.get(i).getVertex1());
            assertEquals(vertices.get(tri[1]), triangles.get(i).getVertex2());
            assertEquals(vertices.get(tri[2]), triangles.get(i).getVertex3());
        }
    }

    @Test
    void triangulate_whenPolygonWithIndices_matchesListOverload() throws NotEnoughVerticesException,
            TriangulatorException {
        final var vertices = points(0, 0, 4, 0, 4, 1, 1, 1, 1, 4, 0, 4);
        final var triangulator = new AutomaticTriangulator2D();

        final var polygonIndices = new ArrayList<int[]>();
        final var listIndices = new ArrayList<int[]>();
        final var polygonTriangles = triangulator.triangulate(new Polygon2D(vertices), polygonIndices);
        final var listTriangles = triangulator.triangulate(vertices, listIndices);

        assertEquals(listTriangles.size(), polygonTriangles.size());
        assertSameIndices(listIndices, polygonIndices);
    }

    @Test
    void selectQuadSplit_whenNoValidDiagonal_returnsEmpty() {
        // bow-tie: both diagonals produce triangles with opposite orientation
        final var quad = points(0, 0, 2, 2, 2, 0, 0, 2);
        final var split = AutomaticTriangulator2D.selectQuadSplit(quad, (i, j, k) -> 1.0);
        assertEquals(0, split.length);
    }

    @Test
    void selectQuadSplit_whenAsymmetricBowTie_returnsEmpty() {
        // edges 0-1 and 2-3 cross: every diagonal yields triangles with opposite orientations
        final var quads = List.of(points(0, 0, 3, 3, 3, 0, 0, 1), points(0, 0, 5, 1, 4, -2, 1, 3),
                points(0, 0, 1, 3, 4, 0, -1, 1));
        for (final var quad : quads) {
            for (var shift = 0; shift < quad.size(); shift++) {
                final var rotated = new ArrayList<>(quad);
                Collections.rotate(rotated, shift);
                assertEquals(0, AutomaticTriangulator2D.selectQuadSplit(rotated, (i, j, k) -> 1.0).length);
            }
        }
    }

    @Test
    void triangulate_whenDegenerateTriangle_throwsTriangulatorException() {
        final var triangulator = new AutomaticTriangulator2D();
        final var colinear = points(0, 0, 1, 0, 2, 0);
        final var repeated = points(1, 1, 1, 1, 3, 2);
        final var nonFinite = points(Double.NaN, 0, 1, 0, 0, 1);
        final var indices = new ArrayList<int[]>();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(colinear, indices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(repeated, indices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(nonFinite, indices));
    }

    @Test
    void triangulate_whenClockwiseLShape_coversPolygonAndMapsIndices() throws TriangulatorException {
        final var vertices = points(0, 0, 0, 4, 1, 4, 1, 1, 4, 1, 4, 0);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{7, 7, 7});
        final var triangles = new AutomaticTriangulator2D().triangulate(vertices, indices);

        assertEquals(vertices.size() - 2, triangles.size());
        assertEquals(triangles.size(), indices.size());
        assertEquals(polygonArea(vertices), totalArea(triangles), ABSOLUTE_ERROR);
        for (var i = 0; i < triangles.size(); i++) {
            final var tri = indices.get(i);
            assertSame(vertices.get(tri[0]), triangles.get(i).getVertex1());
            assertSame(vertices.get(tri[1]), triangles.get(i).getVertex2());
            assertSame(vertices.get(tri[2]), triangles.get(i).getVertex3());
        }
        assertEquals(triangles.size(), new AutomaticTriangulator2D().triangulate(vertices, null).size());
    }

    @Test
    void triangulate_whenThinPentagonInBothOrientations_returnsThreeTrianglesCoveringPolygon()
            throws TriangulatorException, NotEnoughVerticesException {
        final var ccw = points(0, 0, 1, 0, 2, 0.01, 3, 0.03, 4, 0.06);
        final var cw = new ArrayList<>(ccw);
        Collections.reverse(cw);
        final var triangulator = new AutomaticTriangulator2D();

        for (final var vertices : List.of(ccw, cw)) {
            final var indices = new ArrayList<int[]>();
            final var triangles = triangulator.triangulate(vertices, indices);

            assertEquals(3, triangles.size());
            assertEquals(3, indices.size());
            assertEquals(0.05, totalArea(triangles), ABSOLUTE_ERROR);
            assertEquals(0.05, polygonArea(vertices), ABSOLUTE_ERROR);
            assertEquals(3, triangulator.triangulate(vertices).size());
            assertEquals(3, triangulator.triangulate(new Polygon2D(vertices)).size());
        }
    }

    @Test
    void triangulate_whenRandomThinConvexPolygons_returnsAllTrianglesCoveringPolygon() throws TriangulatorException {
        final var random = new Random(126L);
        final var triangulator = new AutomaticTriangulator2D();

        for (final var scale : new double[]{0.01, 0.001}) {
            for (var iter = 0; iter < 200; iter++) {
                final var n = 5 + random.nextInt(36);
                final var vertices = new ArrayList<Point2D>();
                for (var k = 0; k < n; k++) {
                    // one angle per sector, so that the polygon is strictly convex and sorted
                    final var angle = 2.0 * Math.PI * (k + 0.1 + 0.8 * random.nextDouble()) / n;
                    vertices.add(new InhomogeneousPoint2D(Math.cos(angle), scale * Math.sin(angle)));
                }

                final var indices = new ArrayList<int[]>();
                final var triangles = triangulator.triangulate(vertices, indices);

                assertEquals(n - 2, triangles.size());
                assertEquals(n - 2, indices.size());
                final var expected = polygonArea(vertices);
                assertEquals(expected, totalArea(triangles), 1e-6 * expected);
            }
        }
    }

    private static List<Point2D> points(final double... coordinates) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < coordinates.length; i += 2) {
            result.add(new InhomogeneousPoint2D(coordinates[i], coordinates[i + 1]));
        }
        return result;
    }

    private static double polygonArea(final List<Point2D> vertices) {
        var sum = 0.0;
        for (var i = 0; i < vertices.size(); i++) {
            final var a = vertices.get(i);
            final var b = vertices.get((i + 1) % vertices.size());
            sum += a.getInhomX() * b.getInhomY() - b.getInhomX() * a.getInhomY();
        }
        return Math.abs(sum) / 2.0;
    }

    private static double totalArea(final List<Triangle2D> triangles) {
        var sum = 0.0;
        for (final var triangle : triangles) {
            sum += triangle.getArea();
        }
        return sum;
    }

    private static void assertSameIndices(final List<int[]> expected, final List<int[]> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertArrayEquals(expected.get(i), actual.get(i));
        }
    }
}
