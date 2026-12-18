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
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class DelaunayTriangulator2DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void constructor_whenCreated_getMethodReturnsExpectedMethod() {
        final var triangulator = new DelaunayTriangulator2D();
        assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void triangulate_whenThreePoints_returnsSingleTriangle() throws TriangulatorException {
        final var points = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 1.0));
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        assertEquals(1, triangles.size());
        assertEquals(0.5, Triangle2D.signedArea(triangles.get(0)), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenClockwiseInput_returnsCounterClockwiseTriangles() throws TriangulatorException {
        final var points = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(0.0, 1.0),
                new InhomogeneousPoint2D(1.0, 0.0));
        final var indices = new ArrayList<int[]>();
        final var triangles = new DelaunayTriangulator2D().triangulate(points, indices);
        assertEquals(1, triangles.size());
        assertTrue(Triangle2D.signedArea(triangles.get(0)) > 0.0);
        assertEquals(1, indices.size());
    }

    @Test
    void triangulate_whenSquare_returnsTwoTriangles() throws TriangulatorException {
        final var points = buildRegularPolygon(4, 1.0, 0.3);
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        assertEquals(2, triangles.size());
        assertEquals(2.0, totalArea(triangles), ABSOLUTE_ERROR);
        assertDelaunay(points, triangles);
    }

    @Test
    void triangulate_whenRegularPolygon_coversPolygon() throws TriangulatorException {
        final var points = buildRegularPolygon(12, 5.0, 0.1);
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        assertEquals(10, triangles.size());
        assertEquals(hullArea(points), totalArea(triangles), 1e-6);
        assertDelaunay(points, triangles);
    }

    @Test
    void triangulate_whenRandomPointClouds_returnsDelaunayTriangulation() throws TriangulatorException {
        final var random = new Random(1234L);
        for (var iter = 0; iter < 20; iter++) {
            final var n = 5 + random.nextInt(200);
            final var points = new ArrayList<Point2D>();
            for (var i = 0; i < n; i++) {
                points.add(new InhomogeneousPoint2D(random.nextDouble() * 10.0 - 5.0,
                        random.nextDouble() * 10.0 - 5.0));
            }
            final var indices = new ArrayList<int[]>();
            final var triangles = new DelaunayTriangulator2D().triangulate(points, indices);

            assertEquals(triangles.size(), indices.size());
            assertEquals(2 * n - 2 - hullSize(points), triangles.size());
            assertEquals(hullArea(points), totalArea(triangles), 1e-6);
            assertDelaunay(points, triangles);

            for (var t = 0; t < triangles.size(); t++) {
                final var idx = indices.get(t);
                assertSame(points.get(idx[0]), triangles.get(t).getVertex1());
                assertSame(points.get(idx[1]), triangles.get(t).getVertex2());
                assertSame(points.get(idx[2]), triangles.get(t).getVertex3());
                assertTrue(Triangle2D.signedArea(triangles.get(t)) > 0.0);
            }
        }
    }

    @Test
    void triangulate_whenIndicesListProvided_clearsListAndKeepsInputUnmodified() throws TriangulatorException {
        final var points = buildRegularPolygon(6, 1.0, 0.0);
        final var copy = new ArrayList<Point2D>();
        for (final var p : points) {
            copy.add(new InhomogeneousPoint2D(p.getInhomX(), p.getInhomY()));
        }
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9});
        new DelaunayTriangulator2D().triangulate(points, indices);
        assertEquals(4, indices.size());
        for (var i = 0; i < points.size(); i++) {
            assertEquals(copy.get(i).getInhomX(), points.get(i).getInhomX(), 0.0);
            assertEquals(copy.get(i).getInhomY(), points.get(i).getInhomY(), 0.0);
        }
    }

    @Test
    void triangulate_whenDuplicatePointInCloud_ignoresDuplicate() throws TriangulatorException {
        final var points = new ArrayList<Point2D>(buildRegularPolygon(5, 1.0, 0.0));
        points.add(new InhomogeneousPoint2D(points.get(0).getInhomX(), points.get(0).getInhomY()));
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        assertFalse(triangles.isEmpty());
        assertEquals(hullArea(points), totalArea(triangles), 1e-4);
    }

    @Test
    void triangulate_whenPointOnEdge_returnsValidTriangulation() throws TriangulatorException {
        final List<Point2D> points = List.of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2.0, 0.0),
                new InhomogeneousPoint2D(0.0, 2.0), new InhomogeneousPoint2D(2.0, 2.0),
                new InhomogeneousPoint2D(1.0, 0.0));
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        assertEquals(4.0, totalArea(triangles), 1e-4);
    }

    @Test
    void triangulate_whenInvalidInput_throwsException() {
        final var triangulator = new DelaunayTriangulator2D();

        // less than 3 points
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.of()));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 1.0))));

        // coincident points
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(1.0, 1.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 1.0))));

        // colinear points
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(2.0, 2.0), new InhomogeneousPoint2D(-3.0, -3.0))));

        // non finite
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(Double.NaN, 1.0))));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(Double.POSITIVE_INFINITY, 1.0))));

        // at infinity
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new HomogeneousPoint2D(1.0, 1.0, 0.0))));
    }

    @Test
    void triangulate_whenHugeAndTinyScale_returnsValidTriangulation() throws TriangulatorException {
        final var random = new Random(99L);
        for (final var scale : new double[]{1e-6, 1e6}) {
            final var points = new ArrayList<Point2D>();
            for (var i = 0; i < 50; i++) {
                points.add(new InhomogeneousPoint2D(random.nextDouble() * scale, random.nextDouble() * scale));
            }
            final var triangles = new DelaunayTriangulator2D().triangulate(points);
            assertEquals(2 * 50 - 2 - hullSize(points), triangles.size());
            assertEquals(hullArea(points), totalArea(triangles), 1e-6 * scale * scale);
        }
    }

    @Test
    void triangulate_whenCalledRepeatedly_returnsSameResult() throws TriangulatorException {
        final var random = new Random(5L);
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 60; i++) {
            points.add(new InhomogeneousPoint2D(random.nextDouble(), random.nextDouble()));
        }
        final var indices1 = new ArrayList<int[]>();
        final var indices2 = new ArrayList<int[]>();
        new DelaunayTriangulator2D().triangulate(points, indices1);
        new DelaunayTriangulator2D().triangulate(points, indices2);
        assertEquals(indices1.size(), indices2.size());
        for (var i = 0; i < indices1.size(); i++) {
            assertArrayEquals(indices1.get(i), indices2.get(i));
        }
    }

    @Test
    void triangulatePolygon_whenConvexPolygon_coversPolygon() throws NotEnoughVerticesException, TriangulatorException {
        final var points = buildRegularPolygon(9, 3.0, 0.2);
        final var polygon = new Polygon2D(points);
        final var triangles = new DelaunayTriangulator2D().triangulate(polygon);
        assertEquals(7, triangles.size());
        assertEquals(Math.abs(polygon.getArea()), totalArea(triangles), 1e-6);
        assertDelaunay(points, triangles);
    }

    @Test
    void triangulatePolygon_whenConcavePolygon_coversPolygon() throws NotEnoughVerticesException, TriangulatorException {
        // L shaped polygon (area 3)
        final var points = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2.0, 0.0),
                new InhomogeneousPoint2D(2.0, 1.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 2.0), new InhomogeneousPoint2D(0.0, 2.0));
        final var triangles = new DelaunayTriangulator2D().triangulate(new Polygon2D(points));
        assertEquals(4, triangles.size());
        assertEquals(3.0, totalArea(triangles), ABSOLUTE_ERROR);

        // the boundary is preserved (delegation to the constrained triangulator): same result
        final var constrained = new ConstrainedDelaunayTriangulator2D().triangulate(points);
        assertEquals(constrained.size(), triangles.size());
        for (var i = 0; i < triangles.size(); i++) {
            assertEquals(Triangle2D.signedArea(constrained.get(i)), Triangle2D.signedArea(triangles.get(i)),
                    ABSOLUTE_ERROR);
        }
        // every triangle is counter-clockwise and lies inside the L shape (no triangle covers the missing corner)
        for (final var t : triangles) {
            assertTrue(Triangle2D.signedArea(t) > 0.0);
            assertFalse(t.isInside(new InhomogeneousPoint2D(1.5, 1.5)));
        }
    }

    @Test
    void isConvex_whenConvexAndNonConvex_returnsExpectedResult() {
        assertTrue(DelaunayTriangulator2D.isConvex(buildRegularPolygon(5, 1.0, 0.0)));

        final var reversed = new ArrayList<>(buildRegularPolygon(5, 1.0, 0.0));
        java.util.Collections.reverse(reversed);
        assertTrue(DelaunayTriangulator2D.isConvex(reversed));

        // less than 3 vertices
        assertFalse(DelaunayTriangulator2D.isConvex(List.of(new InhomogeneousPoint2D(0.0, 0.0))));

        // concave
        assertFalse(DelaunayTriangulator2D.isConvex(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2.0, 0.0),
                new InhomogeneousPoint2D(2.0, 2.0), new InhomogeneousPoint2D(1.0, 0.5),
                new InhomogeneousPoint2D(0.0, 2.0))));

        // colinear consecutive vertices
        assertFalse(DelaunayTriangulator2D.isConvex(List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(2.0, 0.0), new InhomogeneousPoint2D(1.0, 1.0))));

        // star shaped (pentagram) polygon: all corners turn to the same side but winds twice
        final var star = new ArrayList<Point2D>();
        for (var i = 0; i < 5; i++) {
            final var angle = 2.0 * Math.PI * 2.0 * i / 5.0;
            star.add(new InhomogeneousPoint2D(Math.cos(angle), Math.sin(angle)));
        }
        assertFalse(DelaunayTriangulator2D.isConvex(star));
    }

    @Test
    void triangulate_whenDuplicatePoints_doesNotProduceDegenerateTriangles() throws TriangulatorException {
        final var points = new ArrayList<Point2D>(buildRegularPolygon(6, 1.0, 0.0));
        points.add(new InhomogeneousPoint2D(points.get(2).getInhomX(), points.get(2).getInhomY()));
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        final var indices = new ArrayList<int[]>();
        final var triangles = new DelaunayTriangulator2D().triangulate(points, indices);
        for (final var triangle : triangles) {
            assertTrue(triangle.getSignedArea() > 1e-9);
        }
        for (final var tri : indices) {
            for (final var index : tri) {
                // duplicates refer to the first occurrence
                assertTrue(index != 6 && index != 8);
            }
        }
        assertEquals(hullArea(points), totalArea(triangles), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenGrid_hasNoDegenerateTriangles() throws TriangulatorException {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 6; i++) {
            for (var j = 0; j < 5; j++) {
                points.add(new InhomogeneousPoint2D(i, j));
            }
        }
        final var triangles = new DelaunayTriangulator2D().triangulate(points);
        for (final var triangle : triangles) {
            assertTrue(triangle.getSignedArea() > 1e-9);
        }
        assertEquals(20.0, totalArea(triangles), ABSOLUTE_ERROR);
        assertDelaunay(points, triangles);
    }

    @Test
    void triangulate_whenNearlyFlatHull_coversHull() throws TriangulatorException, NotEnoughVerticesException {
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(0.5, -1e-9), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(1.0, 1.0), new InhomogeneousPoint2D(0.0, 1.0));
        final var triangulator = new DelaunayTriangulator2D();
        assertTrue(DelaunayTriangulator2D.isConvex(points));

        final var triangles = triangulator.triangulate(points);
        assertEquals(hullArea(points), totalArea(triangles), 1e-15);
        assertDelaunay(points, triangles);

        final var polygonTriangles = triangulator.triangulate(new Polygon2D(points));
        assertEquals(1.0 + 0.5e-9, totalArea(polygonTriangles), 1e-15);
        assertTrue(Triangle2D.isInside(polygonTriangles.stream()
                .filter(t -> t.isInside(new InhomogeneousPoint2D(0.5, -0.4e-9), 0.0))
                .findFirst().orElseThrow(), new InhomogeneousPoint2D(0.5, -0.4e-9), 0.0));
    }

    @Test
    void triangulatePolygon_whenNonFiniteVertices_throwsException() {
        final var triangulator = new DelaunayTriangulator2D();
        final var withNaN = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(2.0, 0.0), new InhomogeneousPoint2D(1.0, Double.NaN),
                new InhomogeneousPoint2D(2.0, 2.0), new InhomogeneousPoint2D(0.0, 2.0));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulatePolygon(withNaN, null));
    }

    @Test
    void triangulateForVoronoi_whenRandomPoints_matchesTriangulateIndices() throws TriangulatorException {
        final var random = new Random(99L);
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 30; i++) {
            points.add(new InhomogeneousPoint2D(random.nextDouble() * 10.0, random.nextDouble() * 10.0));
        }
        final var triangulator = new DelaunayTriangulator2D();
        final var indices = new ArrayList<int[]>();
        triangulator.triangulate(points, indices);

        final var result = triangulator.triangulateForVoronoi(points);

        assertEquals(indices.size(), result.triangles().size());
        for (var i = 0; i < indices.size(); i++) {
            assertArrayEquals(indices.get(i), result.triangles().get(i));
        }
        assertEquals(points.size(), result.uniqueToOriginal().size());
        for (var i = 0; i < points.size(); i++) {
            assertEquals(i, result.uniqueToOriginal().get(i));
        }
        for (final var tri : result.triangles()) {
            assertTrue(Triangle2D.signedArea(new Triangle2D(points.get(tri[0]), points.get(tri[1]),
                    points.get(tri[2]))) > 0.0);
        }
    }

    @Test
    void triangulateForVoronoi_whenDuplicatePoints_mergesDuplicatesIntoFirstOccurrence()
            throws TriangulatorException {
        final var points = new ArrayList<Point2D>();
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(1.0, 0.0));
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(0.0, 1.0));
        points.add(new InhomogeneousPoint2D(1.0, 0.0));

        final var result = new DelaunayTriangulator2D().triangulateForVoronoi(points);

        assertEquals(List.of(0, 1, 3), result.uniqueToOriginal());
        assertEquals(1, result.triangles().size());
        final var tri = result.triangles().get(0);
        for (final var index : tri) {
            assertTrue(result.uniqueToOriginal().contains(index));
        }
    }

    @Test
    void triangulateForVoronoi_whenColinearPoints_throwsTriangulatorException() {
        final var triangulator = new DelaunayTriangulator2D();
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 1.0), new InhomogeneousPoint2D(2.0, 2.0));

        assertThrows(TriangulatorException.class, () -> triangulator.triangulateForVoronoi(points));
    }

    @Test
    void triangulateForVoronoi_whenTooFewPoints_throwsTriangulatorException() {
        final var triangulator = new DelaunayTriangulator2D();
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 1.0));

        assertThrows(TriangulatorException.class, () -> triangulator.triangulateForVoronoi(points));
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
        final var triangulator = new DelaunayTriangulator2D();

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
        final var triangulator = new DelaunayTriangulator2D();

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
        final var triangulator = new DelaunayTriangulator2D();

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

    @Test
    void size_whenTwoAxes_returnsLongestSide() {
        assertEquals(4.0, DelaunayTriangulator2D.size(new double[]{0.0, 1.0, 3.0}, new double[]{2.0, 6.0, 4.0}),
                0.0);
        assertEquals(5.0, DelaunayTriangulator2D.size(new double[]{0.0, 5.0}, new double[]{1.0, 2.0}), 0.0);
    }

    @Test
    void size_whenThreeAxes_returnsLongestSide() {
        assertEquals(9.0, DelaunayTriangulator2D.size(
                new double[]{0.0, 1.0}, new double[]{0.0, 2.0}, new double[]{-4.0, 5.0}), 0.0);
    }

    @Test
    void size_whenTranslated_isUnchanged() {
        final var x = new double[]{0.0, 2.0, 1.0};
        final var y = new double[]{0.0, 1.0, 3.0};
        final var tx = new double[]{1e3, 1e3 + 2.0, 1e3 + 1.0};
        final var ty = new double[]{-1e3, -1e3 + 1.0, -1e3 + 3.0};

        assertEquals(DelaunayTriangulator2D.size(x, y), DelaunayTriangulator2D.size(tx, ty), 1e-9);
    }

    @Test
    void size_whenScaled_scalesLinearly() {
        for (final var scale : new double[]{1e-6, 1e6}) {
            final var x = new double[]{0.0, 2.0 * scale};
            final var y = new double[]{0.0, scale};
            assertEquals(2.0 * scale, DelaunayTriangulator2D.size(x, y), 1e-12 * scale);
        }
    }

    @Test
    void size_whenCoincidentPoints_returnsZero() {
        assertEquals(0.0, DelaunayTriangulator2D.size(new double[]{1.0, 1.0}, new double[]{2.0, 2.0}), 0.0);
        assertEquals(0.0, DelaunayTriangulator2D.size(
                new double[]{1.0, 1.0}, new double[]{2.0, 2.0}, new double[]{3.0, 3.0}), 0.0);
    }

    @Test
    void size_whenNaNCoordinate_returnsNaN() {
        assertTrue(Double.isNaN(DelaunayTriangulator2D.size(new double[]{0.0, Double.NaN}, new double[]{0.0, 1.0})));
        assertTrue(Double.isNaN(DelaunayTriangulator2D.size(
                new double[]{0.0, 1.0}, new double[]{0.0, 1.0}, new double[]{Double.NaN, 1.0})));
    }

    @Test
    void minArea_whenTwoAndThreeAxes_isRelativeToSquaredSize() {
        final var x = new double[]{0.0, 2.0};
        final var y = new double[]{0.0, 1.0};
        final var z = new double[]{0.0, 4.0};

        assertEquals(DelaunayTriangulator2D.RELATIVE_TOLERANCE * 4.0, DelaunayTriangulator2D.minArea(x, y), 1e-24);
        assertEquals(DelaunayTriangulator2D.RELATIVE_TOLERANCE * 16.0, DelaunayTriangulator2D.minArea(x, y, z),
                1e-24);
    }

    @Test
    void minArea_whenTranslatedOrScaled_followsSize() {
        final var x = new double[]{1e3, 1e3 + 1.0};
        final var y = new double[]{1e3, 1e3 + 1.0};
        assertEquals(DelaunayTriangulator2D.RELATIVE_TOLERANCE, DelaunayTriangulator2D.minArea(x, y), 1e-20);

        for (final var scale : new double[]{1e-6, 1e6}) {
            final var sx = new double[]{0.0, scale};
            final var sy = new double[]{0.0, scale};
            assertEquals(DelaunayTriangulator2D.RELATIVE_TOLERANCE * scale * scale,
                    DelaunayTriangulator2D.minArea(sx, sy),
                    DelaunayTriangulator2D.RELATIVE_TOLERANCE * scale * scale * 1e-9);
        }
    }

    @Test
    void minArea_whenCoincidentPoints_returnsZero() {
        assertEquals(0.0, DelaunayTriangulator2D.minArea(new double[]{1.0, 1.0}, new double[]{2.0, 2.0}), 0.0);
    }

    @Test
    void areaTolerance_whenNearOrigin_returnsMinArea() {
        final var x = new double[]{0.0, 2.0};
        final var y = new double[]{0.0, 1.0};
        assertEquals(DelaunayTriangulator2D.minArea(x, y), DelaunayTriangulator2D.areaTolerance(x, y), 0.0);
    }

    @Test
    void areaTolerance_whenFarFromOrigin_returnsRoundingError() {
        final var x = new double[]{1e6, 1e6 + 1.0};
        final var y = new double[]{0.0, 1.0};
        final var expected = 4.0 * Math.ulp(1.0) * (1e6 + 1.0);
        assertTrue(expected > DelaunayTriangulator2D.minArea(x, y));
        assertEquals(expected, DelaunayTriangulator2D.areaTolerance(x, y), 1e-20);
    }

    @Test
    void areaTolerance_whenNaNCoordinate_returnsNaN() {
        assertTrue(Double.isNaN(
                DelaunayTriangulator2D.areaTolerance(new double[]{Double.NaN, 1.0}, new double[]{0.0, 1.0})));
    }

    @Test
    void minArea_whenNaNCoordinate_returnsNaN() {
        assertTrue(Double.isNaN(DelaunayTriangulator2D.minArea(new double[]{Double.NaN, 1.0}, new double[]{0.0, 1.0})));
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
        final var triangulator = new DelaunayTriangulator2D();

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


    @Test
    void triangulate_whenThinPentagonOfIssue_returnsThreeTriangles()
            throws TriangulatorException, NotEnoughVerticesException {
        final var points = vertices(0, 0, 1, 0, 2, 0.01, 3, 0.03, 4, 0.06);

        final var indices = new ArrayList<int[]>();
        final var triangles = new DelaunayTriangulator2D().triangulate(points, indices);
        assertThinPentagon(points, triangles, indices);

        final var withoutIndices = new DelaunayTriangulator2D().triangulate(points);
        assertEquals(3, withoutIndices.size());
        assertEquals(0.05, totalArea(withoutIndices), 1e-12);

        final var polygon = new Polygon2D(points);
        final var polygonIndices = new ArrayList<int[]>();
        final var polygonTriangles = new DelaunayTriangulator2D().triangulate(polygon, polygonIndices);
        assertThinPentagon(points, polygonTriangles, polygonIndices);

        final var polygonWithoutIndices = new DelaunayTriangulator2D().triangulate(polygon);
        assertEquals(3, polygonWithoutIndices.size());
        assertEquals(0.05, totalArea(polygonWithoutIndices), 1e-12);
    }

    @Test
    void triangulate_whenRandomThinClouds_coversHullAndIsDelaunay() throws TriangulatorException {
        final var random = new Random(126L);
        for (final var height : new double[]{0.01, 0.001}) {
            for (var iter = 0; iter < 300; iter++) {
                final var n = 4 + random.nextInt(57);
                final var angle = iter % 2 == 0 ? 0.0 : random.nextDouble() * 2.0 * Math.PI;
                final var cos = Math.cos(angle);
                final var sin = Math.sin(angle);
                final var points = new ArrayList<Point2D>();
                for (var i = 0; i < n; i++) {
                    final var px = random.nextDouble();
                    final var py = random.nextDouble() * height;
                    points.add(new InhomogeneousPoint2D(px * cos - py * sin, px * sin + py * cos));
                }

                final var triangles = new DelaunayTriangulator2D().triangulate(points);

                final var hullArea = hullArea(points);
                assertEquals(hullArea, totalArea(triangles), 1e-6 * hullArea);
                assertEquals(2 * n - 2 - hullSize(points), triangles.size());
                for (final var triangle : triangles) {
                    assertTrue(Triangle2D.signedArea(triangle) > 0.0);
                }
                assertRelativeDelaunay(points, triangles);
            }
        }
    }

    @Test
    void triangulate_whenThinGrid_returnsAllTriangles() throws TriangulatorException {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 30; i++) {
            for (var j = 0; j < 30; j++) {
                points.add(new InhomogeneousPoint2D(i, j * 0.001));
            }
        }

        final var triangles = new DelaunayTriangulator2D().triangulate(points);

        assertEquals(1682, triangles.size());
        assertEquals(hullArea(points), totalArea(triangles), 1e-6 * hullArea(points));
    }

    @Test
    void triangulate_whenRotatedThinGrids_everyInteriorEdgeIsSharedByTwoTriangles() throws TriangulatorException {
        final var triangulator = new DelaunayTriangulator2D();
        final var cos = Math.cos(0.4);
        final var sin = Math.sin(0.4);
        for (var columns = 2; columns <= 13; columns++) {
            for (var rows = 2; rows <= 13; rows++) {
                for (final var rotated : new boolean[]{false, true}) {
                    final var points = new ArrayList<Point2D>();
                    for (var i = 0; i < columns * rows; i++) {
                        final var px = 0.1 * (i % columns);
                        final var py = 1e-4 * (i / columns);
                        points.add(rotated ? new InhomogeneousPoint2D(px * cos - py * sin, px * sin + py * cos)
                                : new InhomogeneousPoint2D(px, py));
                    }

                    final var indices = new ArrayList<int[]>();
                    final var triangles = triangulator.triangulate(points, indices);

                    final var hullArea = hullArea(points);
                    assertEquals(hullArea, totalArea(triangles), 1e-6 * hullArea);
                    assertSimpleBoundary(indices);
                }
            }
        }
    }

    @Test
    void triangulate_whenThinParabola_returnsAllTriangles() throws TriangulatorException {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 50; i++) {
            final var px = i / 49.0;
            points.add(new InhomogeneousPoint2D(px, 0.01 * px * px));
        }

        final var triangles = new DelaunayTriangulator2D().triangulate(points);

        assertEquals(48, triangles.size());
        assertEquals(hullArea(points), totalArea(triangles), 1e-6 * hullArea(points));
    }

    @Test
    void triangulate_whenThinCloudWithDuplicatedPoints_indicesReferToFirstOccurrences()
            throws TriangulatorException {
        final var random = new Random(7L);
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 20; i++) {
            points.add(new InhomogeneousPoint2D(random.nextDouble(), random.nextDouble() * 0.001));
        }
        for (var i = 0; i < 10; i++) {
            final var source = points.get(i);
            points.add(new InhomogeneousPoint2D(source.getInhomX(), source.getInhomY()));
        }

        final var indices = new ArrayList<int[]>();
        final var triangles = new DelaunayTriangulator2D().triangulate(points, indices);

        assertEquals(hullArea(points), totalArea(triangles), 1e-6 * hullArea(points));
        for (final var tri : indices) {
            for (final var index : tri) {
                assertTrue(index < 20);
            }
        }
    }

    @Test
    void triangulate_whenDenseCircle_returnsAllTriangles() throws TriangulatorException {
        final var points = buildRegularPolygon(20000, 1.0, 0.0);

        final var triangles = new DelaunayTriangulator2D().triangulate(points);

        assertEquals(19998, triangles.size());
    }

    @Test
    void triangulate_whenTrianglesAreDegenerate_throwsTriangulatorException() {
        final var random = new Random(3L);
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 30; i++) {
            points.add(new InhomogeneousPoint2D(random.nextDouble(), random.nextDouble() * 1e-10));
        }

        final var triangulator = new DelaunayTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(points));
    }

    private static void assertThinPentagon(final List<Point2D> points, final List<Triangle2D> triangles,
                                           final List<int[]> indices) {
        assertEquals(3, triangles.size());
        assertEquals(3, indices.size());
        assertEquals(0.05, totalArea(triangles), 1e-12);
        for (var t = 0; t < triangles.size(); t++) {
            assertTrue(Triangle2D.signedArea(triangles.get(t)) > 0.0);
            for (var k = 0; k < 3; k++) {
                assertSame(points.get(indices.get(t)[k]), triangles.get(t).getVertices().get(k));
            }
        }
    }

    /**
     * Asserts that no edge is used twice in the same direction, and that each vertex starts at most one edge that
     * belongs to a single triangle, so that such edges are the boundary and any other is shared by two triangles.
     *
     * @param indices vertex indices of each triangle.
     */
    private static void assertSimpleBoundary(final List<int[]> indices) {
        final var edges = new HashSet<Long>();
        for (final var tri : indices) {
            for (var k = 0; k < 3; k++) {
                assertTrue(edges.add(DelaunayTriangulator2D.key(tri[k], tri[(k + 1) % 3])));
            }
        }
        final var starts = new HashSet<Integer>();
        for (final var tri : indices) {
            for (var k = 0; k < 3; k++) {
                if (!edges.contains(DelaunayTriangulator2D.key(tri[(k + 1) % 3], tri[k]))) {
                    assertTrue(starts.add(tri[k]));
                }
            }
        }
    }

    private static void assertRelativeDelaunay(final List<Point2D> points, final List<Triangle2D> triangles) {
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            final var b = triangle.getVertex2();
            final var c = triangle.getVertex3();
            for (final var p : points) {
                if (p == a || p == b || p == c) {
                    continue;
                }
                final var det = DelaunayEngine.inCircle(a.getInhomX(), a.getInhomY(), b.getInhomX(),
                        b.getInhomY(), c.getInhomX(), c.getInhomY(), p.getInhomX(), p.getInhomY());
                final var size = Math.max(Math.max(a.distanceTo(b), a.distanceTo(c)),
                        Math.max(a.distanceTo(p), b.distanceTo(p)));
                assertTrue(det <= 1e-6 * Math.pow(size, 4), "point inside circumcircle, det = " + det);
            }
        }
    }

    private static List<Point2D> buildRegularPolygon(final int sides, final double radius, final double phase) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < sides; i++) {
            final var angle = phase + 2.0 * Math.PI * i / sides;
            result.add(new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle)));
        }
        return result;
    }

    private static double totalArea(final List<Triangle2D> triangles) {
        var area = 0.0;
        for (final var triangle : triangles) {
            area += Triangle2D.area(triangle);
        }
        return area;
    }

    private static void assertDelaunay(final List<Point2D> points, final List<Triangle2D> triangles) {
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            final var b = triangle.getVertex2();
            final var c = triangle.getVertex3();
            for (final var p : points) {
                if (p == a || p == b || p == c) {
                    continue;
                }
                final var det = DelaunayEngine.inCircle(a.getInhomX(), a.getInhomY(), b.getInhomX(),
                        b.getInhomY(), c.getInhomX(), c.getInhomY(), p.getInhomX(), p.getInhomY());
                assertTrue(det <= 1e-6, "point inside circumcircle, det = " + det);
            }
        }
    }

    private static List<Point2D> hull(final List<Point2D> points) {
        final var sorted = new ArrayList<>(points);
        sorted.sort(Comparator.<Point2D>comparingDouble(Point2D::getInhomX).thenComparingDouble(Point2D::getInhomY));
        final var result = new ArrayList<Point2D>();
        for (var pass = 0; pass < 2; pass++) {
            final var start = result.size();
            for (final var p : sorted) {
                while (result.size() >= start + 2 && cross(result.get(result.size() - 2),
                        result.get(result.size() - 1), p) <= 0.0) {
                    result.remove(result.size() - 1);
                }
                result.add(p);
            }
            result.remove(result.size() - 1);
            java.util.Collections.reverse(sorted);
        }
        return result;
    }

    private static double cross(final Point2D o, final Point2D a, final Point2D b) {
        return (a.getInhomX() - o.getInhomX()) * (b.getInhomY() - o.getInhomY())
                - (a.getInhomY() - o.getInhomY()) * (b.getInhomX() - o.getInhomX());
    }

    private static int hullSize(final List<Point2D> points) {
        return hull(points).size();
    }

    private static double hullArea(final List<Point2D> points) {
        final var hull = hull(points);
        var area = 0.0;
        for (var i = 0; i < hull.size(); i++) {
            final var p = hull.get(i);
            final var q = hull.get((i + 1) % hull.size());
            area += p.getInhomX() * q.getInhomY() - q.getInhomX() * p.getInhomY();
        }
        return Math.abs(area) / 2.0;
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
