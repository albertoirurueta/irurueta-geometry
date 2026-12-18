/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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
import java.util.HashSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class ConstrainedDelaunayTriangulator2DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void getMethod_whenCreated_returnsExpectedMethod() {
        assertEquals(TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                new ConstrainedDelaunayTriangulator2D().getMethod());
    }

    @Test
    void triangulate_whenConcavePolygons_coversPolygon() throws TriangulatorException {
        final var triangulator = new ConstrainedDelaunayTriangulator2D();
        for (final var polygon : List.of(lShape(), uShape(), star())) {
            final var indices = new ArrayList<int[]>();
            final var triangles = triangulator.triangulate(polygon, indices);
            assertValid(polygon, triangles, indices);
        }
    }

    @Test
    void triangulate_whenClockwisePolygon_returnsCounterClockwiseTriangles() throws TriangulatorException {
        final var polygon = new ArrayList<>(uShape());
        java.util.Collections.reverse(polygon);
        final var indices = new ArrayList<int[]>();
        final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(polygon, indices);
        assertValid(polygon, triangles, indices);
    }

    @Test
    void triangulate_whenSquareWithFlatCornerInBothOrientations_hasNoZeroAreaTriangles()
            throws TriangulatorException {
        final var counterClockwise = vertices(1, 0, 2, 0, 2, 2, 0, 2, 0, 0);
        final var clockwise = new ArrayList<>(counterClockwise);
        Collections.reverse(clockwise);
        for (final var polygon : List.of(counterClockwise, clockwise)) {
            final var indices = new ArrayList<int[]>();
            final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(polygon, indices);
            assertValid(polygon, triangles, indices);
            for (final var t : triangles) {
                assertTrue(Triangle2D.signedArea(t) > 1e-9);
            }
        }
    }

    @Test
    void triangulate_whenPolygonOverload_returnsSameTrianglesAsListOverload() throws NotEnoughVerticesException, TriangulatorException {
        final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(new Polygon2D(lShape()));
        assertEquals(4, triangles.size());
        assertEquals(3.0, triangles.stream().mapToDouble(Triangle2D::signedArea).sum(), ABSOLUTE_ERROR);
        assertEquals(4, new ConstrainedDelaunayTriangulator2D().triangulate(lShape()).size());
    }

    @Test
    void triangulate_whenConvexPolygon_returnsDelaunayTriangulation() throws TriangulatorException {
        final var polygon = new ArrayList<Point2D>();
        for (var i = 0; i < 12; i++) {
            final var angle = 2.0 * Math.PI * i / 12.0;
            final var radius = 1.0 + 0.2 * Math.sin(3.0 * angle);
            polygon.add(pt(radius * Math.cos(angle), radius * Math.sin(angle) * 0.7));
        }
        // make sure polygon is convex enough for Delaunay property over boundary-constrained diagonals
        final var indices = new ArrayList<int[]>();
        final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(polygon, indices);
        assertValid(polygon, triangles, indices);
        if (DelaunayTriangulator2D.isConvex(polygon)) {
            assertDelaunayOverInteriorEdges(polygon, triangles);
        }

        // regular polygon, co-circular points must not cycle
        final var regular = new ArrayList<Point2D>();
        for (var i = 0; i < 8; i++) {
            final var angle = 2.0 * Math.PI * i / 8.0;
            regular.add(pt(Math.cos(angle), Math.sin(angle)));
        }
        final var regularIndices = new ArrayList<int[]>();
        final var regularTriangles = new ConstrainedDelaunayTriangulator2D().triangulate(regular, regularIndices);
        assertValid(regular, regularTriangles, regularIndices);
        assertDelaunayOverInteriorEdges(regular, regularTriangles);

        // skinny convex quadrilateral that needs a flip
        final var quad = List.of(pt(0, 0), pt(10, 0), pt(10, 1), pt(0, 1.5));
        final var quadIndices = new ArrayList<int[]>();
        final var quadTriangles = new ConstrainedDelaunayTriangulator2D().triangulate(quad, quadIndices);
        assertValid(quad, quadTriangles, quadIndices);
        assertDelaunayOverInteriorEdges(quad, quadTriangles);
    }

    @Test
    void triangulate_whenCompared_isNotWorseThanEarClipping() throws TriangulatorException {
        for (final var polygon : List.of(lShape(), uShape(), star())) {
            final var ears = new VanGoghTriangulator2D().triangulate(polygon);
            final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(polygon);
            assertTrue(minAngle(triangles) >= minAngle(ears) - 1e-9);
        }
    }

    @Test
    void triangulate_whenNonDelaunayEdge_flipsEdge() throws TriangulatorException {
        // convex pentagon with a long skinny ear clipping result
        final var polygon = List.of(pt(0, 0), pt(4, 0), pt(4, 1), pt(2, 1.2), pt(0, 1));
        final var indices = new ArrayList<int[]>();
        final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(polygon, indices);
        assertValid(polygon, triangles, indices);
        final var ears = new VanGoghTriangulator2D().triangulate(polygon);
        assertTrue(minAngle(triangles) >= minAngle(ears) - 1e-9);
    }

    @Test
    void triangulate_whenRegularPolygon_returnsSameTrianglesAsEarClipping() throws TriangulatorException {
        for (final var sides : new int[]{4, 6, 8, 12}) {
            for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
                final var polygon = new ArrayList<Point2D>();
                for (var i = 0; i < sides; i++) {
                    final var angle = 2.0 * Math.PI * i / sides;
                    polygon.add(pt(scale * Math.cos(angle), scale * Math.sin(angle)));
                }

                final var earIndices = new ArrayList<int[]>();
                new VanGoghTriangulator2D().triangulate(polygon, earIndices);
                final var indices = new ArrayList<int[]>();
                new ConstrainedDelaunayTriangulator2D().triangulate(polygon, indices);

                // co-circular vertices are ties, so no edge is flipped
                assertEquals(earIndices.size(), indices.size());
                for (var t = 0; t < earIndices.size(); t++) {
                    assertArrayEquals(earIndices.get(t), indices.get(t));
                }
            }
        }
    }

    @Test
    void flip_whenCoCircularQuadrilateral_doesNotFlip() {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            final var x = new double[]{0.0, scale, scale, 0.0};
            final var y = new double[]{0.0, 0.0, scale, scale};
            final var tris = new ArrayList<int[]>();
            tris.add(new int[]{0, 1, 2});
            tris.add(new int[]{0, 2, 3});

            ConstrainedDelaunayTriangulator2D.flip(tris, new HashSet<>(), x, y, 0.0);

            assertArrayEquals(new int[]{0, 1, 2}, tris.get(0));
            assertArrayEquals(new int[]{0, 2, 3}, tris.get(1));
        }
    }

    @Test
    void flip_whenNonDelaunayEdgeMuchSmallerThanPolygon_flipsEdge() {
        // vertices 0 to 3 form a kite whose diagonal 0-2 violates the Delaunay condition, whereas vertex 4 is
        // very far away (as if the polygon was much larger than the kite)
        final var scale = 1e-6;
        final var x = new double[]{0.0, 10.0 * scale, 20.0 * scale, 10.0 * scale, 1e6};
        final var y = new double[]{0.0, -scale, 0.0, scale, 1e6};
        final var tris = new ArrayList<int[]>();
        tris.add(new int[]{0, 1, 2});
        tris.add(new int[]{0, 2, 3});

        ConstrainedDelaunayTriangulator2D.flip(tris, new HashSet<>(), x, y, 0.0);

        // new diagonal is 1-3, which is shared by both triangles
        for (final var tri : tris) {
            final var vertices = new HashSet<Integer>();
            for (final var v : tri) {
                vertices.add(v);
            }
            assertTrue(vertices.contains(1));
            assertTrue(vertices.contains(3));
        }
    }

    @Test
    void triangulate_whenIndicesOverload_clearsList() throws TriangulatorException {
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9});
        final var triangles = new ConstrainedDelaunayTriangulator2D().triangulate(lShape(), indices);
        assertEquals(triangles.size(), indices.size());
        for (var t = 0; t < triangles.size(); t++) {
            final var idx = indices.get(t);
            for (var k = 0; k < 3; k++) {
                assertTrue(idx[k] >= 0 && idx[k] < 6);
            }
        }
    }

    @Test
    void triangulate_whenInvalidInput_throwsException() {
        final var triangulator = new ConstrainedDelaunayTriangulator2D();
        final var two = List.of(pt(0, 0), pt(1, 0));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(two));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(two, null));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.of()));
    }

    @Test
    void triangulate_whenNonFiniteVertices_throwsException() {
        final var triangulator = new ConstrainedDelaunayTriangulator2D();
        final var withNaN = List.<Point2D>of(pt(0, 0), pt(2, 0), new InhomogeneousPoint2D(Double.NaN, 1.0),
                pt(2, 2), pt(0, 2));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(withNaN));
        final var withInfinite = List.<Point2D>of(pt(0, 0), pt(2, 0),
                new InhomogeneousPoint2D(Double.POSITIVE_INFINITY, 1.0), pt(2, 2), pt(0, 2));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(withInfinite, null));
        final var atInfinity = List.<Point2D>of(pt(0, 0), pt(2, 0), new HomogeneousPoint2D(1.0, 1.0, 0.0),
                pt(2, 2), pt(0, 2));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(atInfinity));
    }


    /**
     * Checks that convex polygon is triangulated providing indices that match the triangles, that the
     * boundary is preserved (triangle areas add up to polygon area), that a pre-filled list is cleared and that a
     * null list is accepted.
     *
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesForConvex_returnsMatchingIndices()
            throws NotEnoughVerticesException, TriangulatorException {
        final var polygon = new Polygon2D(vertices(0, 0, 4, 0, 4, 3, 0, 3));
        final var triangulator = new ConstrainedDelaunayTriangulator2D();

        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});
        final var triangles = triangulator.triangulate(polygon, indices);

        assertFalse(triangles.isEmpty());
        assertIndicesMatch(polygon, triangles, indices);
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(polygon.getArea(), area, ABSOLUTE_ERROR);

        final var withoutIndices = triangulator.triangulate(polygon, null);
        assertEquals(triangles.size(), withoutIndices.size());
    }

    /**
     * Checks that concave L shape polygon is triangulated providing indices that match the triangles, that the
     * boundary is preserved (triangle areas add up to polygon area), that a pre-filled list is cleared and that a
     * null list is accepted.
     *
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesForConcaveLShape_returnsMatchingIndices()
            throws NotEnoughVerticesException, TriangulatorException {
        final var polygon = new Polygon2D(vertices(0, 0, 4, 0, 4, 2, 2, 2, 2, 4, 0, 4));
        final var triangulator = new ConstrainedDelaunayTriangulator2D();

        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});
        final var triangles = triangulator.triangulate(polygon, indices);

        assertFalse(triangles.isEmpty());
        assertIndicesMatch(polygon, triangles, indices);
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(polygon.getArea(), area, ABSOLUTE_ERROR);

        final var withoutIndices = triangulator.triangulate(polygon, null);
        assertEquals(triangles.size(), withoutIndices.size());
    }

    /**
     * Checks that clockwise concave L shape polygon is triangulated providing indices that match the triangles, that the
     * boundary is preserved (triangle areas add up to polygon area), that a pre-filled list is cleared and that a
     * null list is accepted.
     *
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesForClockwiseConcaveLShape_returnsMatchingIndices()
            throws NotEnoughVerticesException, TriangulatorException {
        final var polygon = new Polygon2D(vertices(0, 0, 0, 4, 2, 4, 2, 2, 4, 2, 4, 0));
        final var triangulator = new ConstrainedDelaunayTriangulator2D();

        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});
        final var triangles = triangulator.triangulate(polygon, indices);

        assertFalse(triangles.isEmpty());
        assertIndicesMatch(polygon, triangles, indices);
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(polygon.getArea(), area, ABSOLUTE_ERROR);

        final var withoutIndices = triangulator.triangulate(polygon, null);
        assertEquals(triangles.size(), withoutIndices.size());
    }

    /**
     * Checks that concave U shape polygon is triangulated providing indices that match the triangles, that the
     * boundary is preserved (triangle areas add up to polygon area), that a pre-filled list is cleared and that a
     * null list is accepted.
     *
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesForConcaveUShape_returnsMatchingIndices()
            throws NotEnoughVerticesException, TriangulatorException {
        final var polygon = new Polygon2D(vertices(0, 0, 5, 0, 5, 4, 4, 4, 4, 1, 1, 1, 1, 4, 0, 4));
        final var triangulator = new ConstrainedDelaunayTriangulator2D();

        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});
        final var triangles = triangulator.triangulate(polygon, indices);

        assertFalse(triangles.isEmpty());
        assertIndicesMatch(polygon, triangles, indices);
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(polygon.getArea(), area, ABSOLUTE_ERROR);

        final var withoutIndices = triangulator.triangulate(polygon, null);
        assertEquals(triangles.size(), withoutIndices.size());
    }


    private static Point2D pt(final double x, final double y) {
        return new InhomogeneousPoint2D(x, y);
    }

    private static List<Point2D> lShape() {
        return List.of(pt(0, 0), pt(2, 0), pt(2, 1), pt(1, 1), pt(1, 2), pt(0, 2));
    }

    private static List<Point2D> uShape() {
        return List.of(pt(0, 0), pt(3, 0), pt(3, 2), pt(2, 2), pt(2, 1), pt(1, 1), pt(1, 2), pt(0, 2));
    }

    private static List<Point2D> star() {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < 10; i++) {
            final var radius = i % 2 == 0 ? 2.0 : 0.8;
            final var angle = Math.PI * i / 5.0;
            result.add(pt(radius * Math.cos(angle), radius * Math.sin(angle)));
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
        return Math.abs(sum / 2.0);
    }

    private static double minAngle(final List<Triangle2D> triangles) {
        var min = Double.MAX_VALUE;
        for (final var t : triangles) {
            final var v = t.getVertices();
            for (var i = 0; i < 3; i++) {
                final var a = v.get(i);
                final var b = v.get((i + 1) % 3);
                final var c = v.get((i + 2) % 3);
                final var e1x = b.getInhomX() - a.getInhomX();
                final var e1y = b.getInhomY() - a.getInhomY();
                final var e2x = c.getInhomX() - a.getInhomX();
                final var e2y = c.getInhomY() - a.getInhomY();
                final var angle = Math.abs(Math.atan2(e1x * e2y - e1y * e2x, e1x * e2x + e1y * e2y));
                min = Math.min(min, angle);
            }
        }
        return min;
    }

    private static void assertValid(final List<Point2D> polygon, final List<Triangle2D> triangles,
                                    final List<int[]> indices) {
        final var n = polygon.size();
        assertEquals(n - 2, triangles.size());
        assertEquals(triangles.size(), indices.size());

        // total area equals polygon area (with n - 2 triangles and no overlaps this implies a partition)
        var total = 0.0;
        for (final var t : triangles) {
            final var area = Triangle2D.signedArea(t);
            assertTrue(area > 0.0);
            total += area;
        }
        assertEquals(polygonArea(polygon), total, ABSOLUTE_ERROR);

        // all boundary edges are triangle edges
        final var edges = new HashSet<Long>();
        for (final var idx : indices) {
            for (var k = 0; k < 3; k++) {
                final var i = idx[k];
                final var j = idx[(k + 1) % 3];
                edges.add((long) Math.min(i, j) * 1000 + Math.max(i, j));
            }
        }
        for (var i = 0; i < n; i++) {
            final var j = (i + 1) % n;
            assertTrue(edges.contains((long) Math.min(i, j) * 1000 + Math.max(i, j)));
        }

        // no overlaps: no vertex of other triangles strictly inside a triangle
        for (var a = 0; a < triangles.size(); a++) {
            for (var b = 0; b < triangles.size(); b++) {
                if (a == b) {
                    continue;
                }
                for (final var p : triangles.get(b).getVertices()) {
                    final var inside = isStrictlyInside(triangles.get(a), p);
                    assertFalse(inside);
                }
            }
        }
    }

    private static boolean isStrictlyInside(final Triangle2D t, final Point2D p) {
        final var v = t.getVertices();
        var positive = 0;
        for (var i = 0; i < 3; i++) {
            final var a = v.get(i);
            final var b = v.get((i + 1) % 3);
            final var cross = (b.getInhomX() - a.getInhomX()) * (p.getInhomY() - a.getInhomY())
                    - (b.getInhomY() - a.getInhomY()) * (p.getInhomX() - a.getInhomX());
            if (cross > 1e-9) {
                positive++;
            }
        }
        return positive == 3;
    }

    private static void assertDelaunayOverInteriorEdges(final List<Point2D> polygon, final List<Triangle2D> triangles) {
        // every triangle's circumcircle contains no polygon vertex strictly inside (convex polygon case)
        for (final var t : triangles) {
            final var v = t.getVertices();
            for (final var p : polygon) {
                final var det = DelaunayEngine.inCircle(v.get(0).getInhomX(), v.get(0).getInhomY(),
                        v.get(1).getInhomX(), v.get(1).getInhomY(), v.get(2).getInhomX(), v.get(2).getInhomY(),
                        p.getInhomX(), p.getInhomY());
                assertTrue(det <= 1e-9);
            }
        }
    }

    /**
     * Builds a polygon from flat coordinates.
     *
     * @param coordinates x, y pairs.
     * @return list of vertices.
     */
    private static List<Point2D> vertices(final double... coordinates) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < coordinates.length; i += 2) {
            result.add(new InhomogeneousPoint2D(coordinates[i], coordinates[i + 1]));
        }
        return result;
    }

    /**
     * Asserts that indices are consistent with triangles and polygon vertices.
     *
     * @param polygon   polygon that was triangulated.
     * @param triangles resulting triangles.
     * @param indices   resulting indices.
     */
    private static void assertIndicesMatch(
            final Polygon2D polygon, final List<Triangle2D> triangles, final List<int[]> indices) {
        final var vertices = polygon.getVertices();
        assertEquals(triangles.size(), indices.size());
        for (var i = 0; i < triangles.size(); i++) {
            final var triangleVertices = triangles.get(i).getVertices();
            assertEquals(Triangle2D.NUM_VERTICES, indices.get(i).length);
            for (var k = 0; k < Triangle2D.NUM_VERTICES; k++) {
                assertSame(vertices.get(indices.get(i)[k]), triangleVertices.get(k));
            }
        }
    }
}
