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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class VanGoghTriangulator2DTest {

    @Test
    void triangulate_whenThreeColinearVertices_throwsTriangulatorException() {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            assertDegenerate(scale, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0);
            assertDegenerate(scale, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0);
        }
    }

    @Test
    void triangulate_whenThreeColinearVerticesWithRounding_throwsTriangulatorException() {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            assertDegenerate(scale, 0.1, 0.1, 0.2, 0.2, 0.3, 0.3);
        }
    }

    @Test
    void triangulate_whenThreeColinearVerticesFarFromOrigin_throwsTriangulatorException() {
        final var random = new Random(12345L);
        final var triangulator = new VanGoghTriangulator2D();
        for (final var offset : new double[]{1e3, 1e5, 5e6}) {
            for (var i = 0; i < 500; i++) {
                final var x = random.nextDouble();
                final var y = random.nextDouble();
                final var vertices = List.<Point2D>of(
                        new InhomogeneousPoint2D(offset, offset),
                        new InhomogeneousPoint2D(offset + x / 3.0, offset + y / 3.0),
                        new InhomogeneousPoint2D(offset + x, offset + y));
                assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
            }
        }
    }

    @Test
    void triangulate_whenSmallSquareFarFromOrigin_returnsTwoTriangles() throws TriangulatorException {
        final var offset = 1e5;
        final var side = 1e-3;
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(offset, offset),
                new InhomogeneousPoint2D(offset + side, offset),
                new InhomogeneousPoint2D(offset + side, offset + side),
                new InhomogeneousPoint2D(offset, offset + side));
        assertEquals(2, new VanGoghTriangulator2D().triangulate(vertices).size());
    }

    @Test
    void triangulate_whenDegeneratePolygonAndPrefilledIndices_clearsIndices() {
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(2.0, 0.0));
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{7, 7, 7});
        final var triangulator = new VanGoghTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices, indices));
        assertTrue(indices.isEmpty());
    }

    @Test
    void triangulate_whenFourColinearVertices_throwsTriangulatorException() {
        assertDegenerate(1.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0);
        assertDegenerate(1e-6, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0);
    }

    @Test
    void triangulate_whenFourCoincidentVertices_throwsTriangulatorException() {
        assertDegenerate(1.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0);
        assertDegenerate(1e-9, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0);
    }

    @Test
    void triangulate_whenNonFiniteVertex_throwsTriangulatorException() {
        final var vertices = new ArrayList<Point2D>();
        vertices.add(new InhomogeneousPoint2D(0.0, 0.0));
        vertices.add(new InhomogeneousPoint2D(1.0, 0.0));
        vertices.add(new InhomogeneousPoint2D(Double.NaN, 1.0));
        vertices.add(new InhomogeneousPoint2D(0.0, 1.0));

        final var triangulator = new VanGoghTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenTinySquare_returnsTwoTriangles() throws TriangulatorException {
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2e-6, 0.0),
                new InhomogeneousPoint2D(2e-6, 2e-6), new InhomogeneousPoint2D(0.0, 2e-6));

        final var triangles = new VanGoghTriangulator2D().triangulate(vertices);

        assertEquals(2, triangles.size());
        assertEquals(4e-12, totalArea(triangles), 1e-24);
    }

    @Test
    void triangulate_whenConcavePolygonAtDifferentScales_returnsSameIndexTriangles() throws TriangulatorException {
        final var reference = new ArrayList<int[]>();
        new VanGoghTriangulator2D().triangulate(concaveVertices(1.0), reference);
        assertEquals(4, reference.size());

        for (final var scale : new double[]{1e-11, 1e-6, 1e6, 1e11}) {
            final var vertices = concaveVertices(scale);
            final var indices = new ArrayList<int[]>();
            final var triangles = new VanGoghTriangulator2D().triangulate(vertices, indices);

            assertEquals(reference.size(), indices.size());
            for (var i = 0; i < reference.size(); i++) {
                assertArrayEquals(reference.get(i), indices.get(i));
            }
            // area of the concave polygon (L shape) is 4 in unit scale
            assertEquals(4.0 * scale * scale, totalArea(triangles), 1e-9 * scale * scale);
        }
    }

    @Test
    void triangulate_whenThinValidTriangle_returnsTriangle() throws TriangulatorException {
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.5, 1e-10));

        final var triangles = new VanGoghTriangulator2D().triangulate(vertices);

        assertEquals(1, triangles.size());
        assertEquals(5e-11, triangles.get(0).getArea(), 1e-20);
    }

    @Test
    void triangulate_whenVertexInTheMiddleOfSide_coversPolygon() throws TriangulatorException {
        for (final var scale : new double[]{1e-6, 1.0, 1e6}) {
            final var vertices = List.<Point2D>of(
                    new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(0.5 * scale, 0.0),
                    new InhomogeneousPoint2D(scale, 0.0), new InhomogeneousPoint2D(scale, scale),
                    new InhomogeneousPoint2D(0.0, scale));

            final var triangles = new VanGoghTriangulator2D().triangulate(vertices);

            assertFalse(triangles.isEmpty());
            assertEquals(scale * scale, totalArea(triangles), 1e-9 * scale * scale);
        }
    }

    @Test
    void triangulate_whenHomogeneousPoints_returnsSameTrianglesAsInhomogeneous() throws TriangulatorException {
        final var inhomogeneous = concaveVertices(1e-3);
        final var homogeneous = new ArrayList<Point2D>();
        for (final var p : inhomogeneous) {
            final var w = 3.0;
            homogeneous.add(new HomogeneousPoint2D(p.getInhomX() * w, p.getInhomY() * w, w));
        }

        final var indices1 = new ArrayList<int[]>();
        final var indices2 = new ArrayList<int[]>();
        new VanGoghTriangulator2D().triangulate(inhomogeneous, indices1);
        final var triangles = new VanGoghTriangulator2D().triangulate(homogeneous, indices2);

        assertEquals(indices1.size(), indices2.size());
        for (var i = 0; i < indices1.size(); i++) {
            assertArrayEquals(indices1.get(i), indices2.get(i));
        }
        assertEquals(4e-6, totalArea(triangles), 1e-12);
    }

    @Test
    void triangulate_whenHomogeneousColinearPoints_throwsTriangulatorException() {
        final var vertices = new ArrayList<Point2D>();
        for (var i = 0; i < 3; i++) {
            vertices.add(new HomogeneousPoint2D(2.0 * i * 1e-3, 2.0 * i * 1e-3, 2.0));
        }
        final var triangulator = new VanGoghTriangulator2D();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    private static final int MIN_SIDES = 3;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    @Test
    void constructor_whenCreated_getMethodReturnsExpectedMethod() {
        final var triangulator = new VanGoghTriangulator2D();
        assertNotNull(triangulator);

        // check method correctness
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void triangulate_whenValidPolygon_returnsExpectedTriangles() throws NotEnoughVerticesException, TriangulatorException {

        final var randomizer = new UniformRandomizer(new Random());
        final var sides = randomizer.nextInt(MIN_SIDES, MAX_SIDES);
        final var radius = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);

        // build vertices list
        final var vertices = buildPolygonVertices(sides, radius);

        // build polygon
        final var polygon = new Polygon2D(vertices);

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        // create point inside of vertex
        final var point1 = new InhomogeneousPoint2D(
                radius / 2.0 * Math.cos(theta),
                radius / 2.0 * Math.sin(theta));

        // create point outside of vertex
        final var point2 = new InhomogeneousPoint2D(
                2.0 * radius * Math.cos(theta),
                2.0 * radius * Math.sin(theta));

        final var triangulator = new VanGoghTriangulator2D();
        final var triangles1 = triangulator.triangulate(polygon);
        final var triangles2 = triangulator.triangulate(vertices);
        final var indices = new ArrayList<int[]>();
        final var triangles3 = triangulator.triangulate(vertices, indices);

        var signedArea1 = 0.0;
        var area1 = 0.0;
        var inside1 = false;
        var inside2 = false;
        for (final var triangle : triangles1) {
            signedArea1 += triangle.getSignedArea();
            area1 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(signedArea1, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(area1, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        var signedArea2 = 0.0;
        var area2 = 0.0;
        inside1 = false;
        for (final var triangle : triangles2) {
            signedArea2 += triangle.getSignedArea();
            area2 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(signedArea2, polygon.getSignedArea(), ABSOLUTE_ERROR);
        assertEquals(area2, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        var area3 = 0.0;
        inside1 = false;
        for (final var triangle : triangles3) {
            area3 += triangle.getArea();
            if (triangle.isInside(point1)) {
                inside1 = true;
            }
            if (triangle.isInside(point2)) {
                inside2 = true;
            }
        }

        assertEquals(area3, polygon.getArea(), ABSOLUTE_ERROR);

        // check that point1 lies inside, but point2 does not
        assertTrue(polygon.isInside(point1));
        assertTrue(inside1);

        assertFalse(polygon.isInside(point2));
        assertFalse(inside2);

        assertFalse(indices.isEmpty());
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
        final var triangulator = new VanGoghTriangulator2D();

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
        final var triangulator = new VanGoghTriangulator2D();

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
        final var triangulator = new VanGoghTriangulator2D();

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
    void triangulate_whenClockwiseQuadOfIssue_returnsCounterclockwiseTrianglesWithExpectedArea()
            throws TriangulatorException, NotEnoughVerticesException {
        final var vertices = vertices(0, 0, 0, 4, 1, 1, 4, 0);
        assertTriangulation(vertices, 4.0, 2);
    }

    @Test
    void triangulate_whenCounterclockwiseQuadOfIssue_returnsExpectedArea() throws TriangulatorException, NotEnoughVerticesException {
        final var vertices = vertices(0, 0, 4, 0, 1, 1, 0, 4);
        assertTriangulation(vertices, 4.0, 2);
    }

    @Test
    void triangulate_whenClockwiseTriangle_returnsOneCounterclockwiseTriangle() throws TriangulatorException, NotEnoughVerticesException {
        final var vertices = vertices(0, 0, 0, 2, 2, 0);
        assertTriangulation(vertices, 2.0, 1);

        final var indices = new ArrayList<int[]>();
        final var triangles = new VanGoghTriangulator2D().triangulate(vertices, indices);
        assertEquals(1, triangles.size());
        assertTrue(triangles.get(0).getSignedArea() > 0.0);
        assertIndicesMatch(new Polygon2D(vertices), triangles, indices);
    }

    @Test
    void triangulate_whenRandomClockwiseSimplePolygons_returnsExpectedArea() throws TriangulatorException, NotEnoughVerticesException {
        final var random = new Random(2024L);
        for (var iter = 0; iter < 400; iter++) {
            final var ccw = randomStarShaped(random);
            final var clockwise = new ArrayList<>(ccw);
            Collections.reverse(clockwise);

            assertTriangulation(clockwise, Math.abs(Polygon2D.signedArea(clockwise)), clockwise.size() - 2);
            assertTriangulation(ccw, Math.abs(Polygon2D.signedArea(ccw)), ccw.size() - 2);
        }
    }

    @Test
    void triangulate_whenRandomPolygonsWithVerticesInTheMiddleOfSides_returnsTrianglesWithAreaAboveTolerance()
            throws TriangulatorException, NotEnoughVerticesException {
        final var random = new Random(77L);
        for (var iter = 0; iter < 400; iter++) {
            final var base = randomStarShaped(random);
            final var vertices = new ArrayList<Point2D>();
            for (var i = 0; i < base.size(); i++) {
                final var a = base.get(i);
                final var b = base.get((i + 1) % base.size());
                vertices.add(a);
                if (random.nextBoolean()) {
                    final var t = 0.2 + 0.6 * random.nextDouble();
                    vertices.add(new InhomogeneousPoint2D(
                            a.getInhomX() + t * (b.getInhomX() - a.getInhomX()),
                            a.getInhomY() + t * (b.getInhomY() - a.getInhomY())));
                }
            }
            final var clockwise = new ArrayList<>(vertices);
            Collections.reverse(clockwise);

            for (final var polygonVertices : List.of(vertices, clockwise)) {
                final var triangles = assertTriangulation(
                        polygonVertices, Math.abs(Polygon2D.signedArea(polygonVertices)), -1);
                for (final var triangle : triangles) {
                    assertTrue(triangle.getArea() > 1e-9);
                }
            }
        }
    }

    @Test
    void triangulate_whenSquareWithFlatVertexStartingAtEveryVertex_returnsThreeTriangles()
            throws TriangulatorException, NotEnoughVerticesException {
        final var base = vertices(1, 0, 2, 0, 2, 2, 0, 2, 0, 0);
        for (var reverse = 0; reverse < 2; reverse++) {
            final var oriented = new ArrayList<>(base);
            if (reverse == 1) {
                Collections.reverse(oriented);
            }
            for (var start = 0; start < oriented.size(); start++) {
                final var rotated = new ArrayList<Point2D>();
                for (var i = 0; i < oriented.size(); i++) {
                    rotated.add(oriented.get((start + i) % oriented.size()));
                }
                final var triangles = assertTriangulation(rotated, 4.0, 3);
                for (final var triangle : triangles) {
                    assertTrue(triangle.getArea() > 1e-9);
                }
            }
        }
    }

    @Test
    void triangulate_whenRepeatedVertex_returnsTrianglesWithoutZeroArea() throws TriangulatorException, NotEnoughVerticesException {
        final var vertices = vertices(0, 0, 1, 0, 1, 0, 1, 1, 0, 1);
        final var reversed = new ArrayList<>(vertices);
        Collections.reverse(reversed);
        for (final var polygonVertices : List.of(vertices, reversed)) {
            final var triangles = assertTriangulation(polygonVertices, 1.0, -1);
            assertTrue(triangles.size() <= polygonVertices.size() - 2);
            for (final var triangle : triangles) {
                assertTrue(triangle.getArea() > 1e-9);
            }
        }
    }

    @Test
    void triangulate_whenAllVerticesRepeated_returnsTrianglesWithoutZeroArea() throws TriangulatorException, NotEnoughVerticesException {
        final var vertices = vertices(0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1, 0, 1, 0, 1);
        final var reversed = new ArrayList<>(vertices);
        Collections.reverse(reversed);
        for (final var polygonVertices : List.of(vertices, reversed)) {
            final var triangles = assertTriangulation(polygonVertices, 1.0, -1);
            for (final var triangle : triangles) {
                assertTrue(triangle.getArea() > 1e-9);
            }
        }
    }

    @Test
    void triangulate_whenColinearPolygonWithMoreThanThreeVertices_throwsTriangulatorException() {
        assertDegenerate(1.0, 0.0, 0.0, 2.0, 0.0, 1.0, 0.0, 3.0, 0.0);
        assertDegenerate(1.0, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 3.0, 0.0, 1.0, 0.0);
    }

    @Test
    void triangulate_whenSmallClockwiseSquareFarFromOrigin_returnsTwoTriangles() throws TriangulatorException, NotEnoughVerticesException {
        final var offset = 1e5;
        final var side = 1e-3;
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(offset, offset),
                new InhomogeneousPoint2D(offset, offset + side),
                new InhomogeneousPoint2D(offset + side, offset + side),
                new InhomogeneousPoint2D(offset + side, offset));
        final var triangles = assertTriangulation(vertices, side * side, 2);
        for (final var triangle : triangles) {
            assertTrue(triangle.getSignedArea() > 0.0);
        }
    }

    private static List<Point2D> buildPolygonVertices(final int sides, final double radius) {
        final var vertices = new ArrayList<Point2D>(sides);
        for (var i = 0; i < sides; i++) {
            final var angle = (double) i / (double) sides * 2.0 * Math.PI;
            final var vertex = new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle));
            vertices.add(vertex);
        }
        return vertices;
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

    /**
     * Builds an L shaped polygon of area 4 (in unit scale) with a concave vertex.
     *
     * @param scale scale of the polygon.
     * @return vertices of the polygon.
     */
    private static List<Point2D> concaveVertices(final double scale) {
        final var coords = new double[][]{{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 2}, {0, 2}};
        final var result = new ArrayList<Point2D>();
        for (final var c : coords) {
            result.add(new InhomogeneousPoint2D(c[0] * scale, c[1] * scale));
        }
        return result;
    }

    /**
     * Sums the area of triangles.
     *
     * @param triangles triangles.
     * @return total area.
     */
    private static double totalArea(final List<Triangle2D> triangles) {
        var area = 0.0;
        for (final var t : triangles) {
            area += t.getArea();
        }
        return area;
    }

    /**
     * Checks that a degenerate polygon is rejected through the four triangulate overloads.
     *
     * @param scale  scale applied to the coordinates.
     * @param coords x and y coordinates of the vertices, interleaved.
     */
    private static void assertDegenerate(final double scale, final double... coords) {
        final var vertices = new ArrayList<Point2D>();
        for (var i = 0; i < coords.length; i += 2) {
            vertices.add(new InhomogeneousPoint2D(coords[i] * scale, coords[i + 1] * scale));
        }
        final var triangulator = new VanGoghTriangulator2D();
        final var indices = new ArrayList<int[]>();
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices, indices));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(new Polygon2D(vertices)));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(new Polygon2D(vertices), indices));
    }

    /**
     * Triangulates through the four overloads and checks area, orientation, indices and count.
     *
     * @param vertices          vertices of the polygon.
     * @param expectedArea      expected total area of triangles.
     * @param expectedTriangles expected number of triangles, or -1 to skip checking it.
     * @return triangles obtained.
     * @throws TriangulatorException if triangulation fails.
     */
    private static List<Triangle2D> assertTriangulation(
            final List<Point2D> vertices, final double expectedArea, final int expectedTriangles)
            throws TriangulatorException, NotEnoughVerticesException {
        final var triangulator = new VanGoghTriangulator2D();
        final var tolerance = 1e-9 * Math.max(1.0, expectedArea);
        final var indices = new ArrayList<int[]>();
        final var polygon = new Polygon2D(vertices);

        final var results = new ArrayList<List<Triangle2D>>();
        results.add(triangulator.triangulate(vertices));
        results.add(triangulator.triangulate(vertices, indices));
        assertIndicesMatch(polygon, results.get(1), indices);
        results.add(triangulator.triangulate(polygon));
        indices.clear();
        results.add(triangulator.triangulate(polygon, indices));
        assertIndicesMatch(polygon, results.get(3), indices);

        for (final var triangles : results) {
            assertEquals(expectedArea, totalArea(triangles), tolerance);
            if (expectedTriangles >= 0) {
                assertEquals(expectedTriangles, triangles.size());
            }
            for (final var triangle : triangles) {
                assertTrue(triangle.getSignedArea() > 0.0);
                assertTrue(isInsidePolygon(triangle, vertices));
            }
        }
        return results.get(0);
    }

    // centroid of the triangle must lie inside the polygon (independent ray casting test)
    private static boolean isInsidePolygon(final Triangle2D triangle, final List<Point2D> vertices) {
        final var cx = (triangle.getVertex1().getInhomX() + triangle.getVertex2().getInhomX()
                + triangle.getVertex3().getInhomX()) / 3.0;
        final var cy = (triangle.getVertex1().getInhomY() + triangle.getVertex2().getInhomY()
                + triangle.getVertex3().getInhomY()) / 3.0;
        var inside = false;
        final var n = vertices.size();
        var j = n - 1;
        for (var i = 0; i < n; i++) {
            final var xi = vertices.get(i).getInhomX();
            final var yi = vertices.get(i).getInhomY();
            final var xj = vertices.get(j).getInhomX();
            final var yj = vertices.get(j).getInhomY();
            if ((yi > cy) != (yj > cy) && cx < (xj - xi) * (cy - yi) / (yj - yi) + xi) {
                inside = !inside;
            }
            j = i;
        }
        return inside;
    }

    // random counterclockwise simple polygon, star-shaped around the origin
    private static List<Point2D> randomStarShaped(final Random random) {
        final var n = 4 + random.nextInt(9);
        final var result = new ArrayList<Point2D>(n);
        for (var i = 0; i < n; i++) {
            // each angle lies in its own sector, so gaps between consecutive angles stay below pi
            final var angle = (i + 0.1 + 0.8 * random.nextDouble()) * 2.0 * Math.PI / n;
            final var radius = 1.0 + 9.0 * random.nextDouble();
            result.add(new InhomogeneousPoint2D(radius * Math.cos(angle), radius * Math.sin(angle)));
        }
        return result;
    }
}
