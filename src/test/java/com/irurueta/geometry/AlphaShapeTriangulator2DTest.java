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
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class AlphaShapeTriangulator2DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void constructor_whenCreated_hasAutomaticAlphaAndExpectedMethod() {
        final var triangulator = new AlphaShapeTriangulator2D();

        assertTrue(triangulator.isAutomaticAlpha());
        assertTrue(Double.isNaN(triangulator.getAlpha()));
        assertEquals(TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void setAlpha_whenValid_getAlphaReturnsValue() {
        final var triangulator = new AlphaShapeTriangulator2D();

        triangulator.setAlpha(2.5);
        assertEquals(2.5, triangulator.getAlpha(), 0.0);
        assertFalse(triangulator.isAutomaticAlpha());

        triangulator.setAlpha(Double.POSITIVE_INFINITY);
        assertEquals(Double.POSITIVE_INFINITY, triangulator.getAlpha(), 0.0);

        triangulator.setAutomaticAlpha();
        assertTrue(triangulator.isAutomaticAlpha());
        assertTrue(Double.isNaN(triangulator.getAlpha()));
    }

    @Test
    void setAlpha_whenNotStrictlyPositive_throwsIllegalArgumentException() {
        final var triangulator = new AlphaShapeTriangulator2D();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(0.0));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(-1.0));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(Double.NaN));
        assertTrue(triangulator.isAutomaticAlpha());
        assertTrue(Double.isNaN(triangulator.getAlpha()));
    }

    @Test
    void triangulate_whenAlphaIsInfinity_equalsDelaunay() throws TriangulatorException {
        final var points = lCloud();
        final var triangulator = new AlphaShapeTriangulator2D();
        triangulator.setAlpha(Double.POSITIVE_INFINITY);

        final var expectedIndices = new ArrayList<int[]>();
        final var expected = new DelaunayTriangulator2D().triangulate(points, expectedIndices);
        final var indices = new ArrayList<int[]>();
        final var result = triangulator.triangulate(points, indices);

        assertEquals(expected.size(), result.size());
        assertEquals(expectedIndices.size(), indices.size());
        for (var i = 0; i < expectedIndices.size(); i++) {
            assertEquals(List.of(expectedIndices.get(i)[0], expectedIndices.get(i)[1], expectedIndices.get(i)[2]),
                    List.of(indices.get(i)[0], indices.get(i)[1], indices.get(i)[2]));
        }
    }

    @Test
    void triangulate_whenAlphaBelowMinimumCircumradius_throwsTriangulatorException() {
        final var points = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 1.0));
        final var triangulator = new AlphaShapeTriangulator2D();
        // circumradius of the right triangle is sqrt(2) / 2 = 0.7071
        triangulator.setAlpha(0.5);

        final var ex = assertThrows(TriangulatorException.class, () -> triangulator.triangulate(points));
        assertTrue(ex.getMessage().contains("alpha"));
    }

    @Test
    void triangulate_whenAlphaEqualsCircumradius_keepsTriangle() throws TriangulatorException {
        final var points = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(0.0, 1.0));
        final var triangulator = new AlphaShapeTriangulator2D();
        triangulator.setAlpha(0.8);

        assertEquals(1, triangulator.triangulate(points).size());
    }

    @Test
    void triangulate_whenLShapedCloudAndSmallAlpha_recoversConcavity() throws TriangulatorException {
        final var points = lCloud();
        final var triangulator = new AlphaShapeTriangulator2D();

        final var hullArea = area(new DelaunayTriangulator2D().triangulate(points));
        // grid cell triangles have circumradius 0.3536, those cutting the notch have 0.5 or more
        triangulator.setAlpha(0.4);
        final var triangles = triangulator.triangulate(points);
        final var alphaArea = area(triangles);

        // the L shape has area 3 (plus a 0.125 corner triangle joining the notch points) whereas its hull has area 3.5
        assertEquals(3.5, hullArea, ABSOLUTE_ERROR);
        assertEquals(3.125, alphaArea, ABSOLUTE_ERROR);
        assertTrue(alphaArea < hullArea);
        for (final var triangle : triangles) {
            assertTrue(Triangle2D.signedArea(triangle) > 0.0);
        }
    }

    @Test
    void triangulate_whenAlphaUnset_isDeterministicAndRecoversConcavity() throws TriangulatorException {
        final var points = largeLCloud();
        final var triangulator = new AlphaShapeTriangulator2D();

        final var hullArea = area(new DelaunayTriangulator2D().triangulate(points));
        final var first = triangulator.triangulate(points);
        final var second = triangulator.triangulate(points);

        assertEquals(first.size(), second.size());
        assertEquals(area(first), area(second), 0.0);
        assertTrue(area(first) < hullArea - ABSOLUTE_ERROR);
        assertTrue(triangulator.isAutomaticAlpha());
        assertTrue(Double.isNaN(triangulator.getAlpha()));
    }

    @Test
    void triangulate_whenIndicesRequested_returnsIndicesMatchingTriangles() throws TriangulatorException {
        final var points = lCloud();
        final var triangulator = new AlphaShapeTriangulator2D();
        triangulator.setAlpha(0.4);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});

        final var triangles = triangulator.triangulate(points, indices);

        assertEquals(triangles.size(), indices.size());
        for (var i = 0; i < triangles.size(); i++) {
            final var triangle = triangles.get(i);
            assertSame(points.get(indices.get(i)[0]), triangle.getVertex1());
            assertSame(points.get(indices.get(i)[1]), triangle.getVertex2());
            assertSame(points.get(indices.get(i)[2]), triangle.getVertex3());
        }
    }

    @Test
    void triangulate_whenTooFewPoints_throwsTriangulatorException() {
        final var points = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0));
        final var triangulator = new AlphaShapeTriangulator2D();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(points));
    }

    @Test
    void triangulate_whenPolygon_delegatesToConstrainedDelaunay() throws Exception {
        final var vertices = List.<Point2D>of(
                new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2.0, 0.0),
                new InhomogeneousPoint2D(2.0, 1.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 2.0), new InhomogeneousPoint2D(0.0, 2.0));
        final var polygon = new Polygon2D(vertices);
        final var triangulator = new AlphaShapeTriangulator2D();
        // alpha is irrelevant for polygons
        triangulator.setAlpha(0.1);

        final var expected = new ConstrainedDelaunayTriangulator2D().triangulate(polygon);
        final var result = triangulator.triangulate(polygon);

        assertEquals(expected.size(), result.size());
        assertEquals(3.0, area(result), ABSOLUTE_ERROR);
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
        final var triangulator = new AlphaShapeTriangulator2D();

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
        final var triangulator = new AlphaShapeTriangulator2D();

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
        final var triangulator = new AlphaShapeTriangulator2D();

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
        final var triangulator = new AlphaShapeTriangulator2D();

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
    void triangulate_whenAlphaIsInfinityAndThinPentagon_returnsThreeTrianglesCoveringPolygon()
            throws TriangulatorException {
        final var points = vertices(0, 0, 1, 0, 2, 0.01, 3, 0.03, 4, 0.06);
        final var triangulator = new AlphaShapeTriangulator2D();
        triangulator.setAlpha(Double.POSITIVE_INFINITY);

        final var triangles = triangulator.triangulate(points);

        assertEquals(3, triangles.size());
        assertEquals(0.05, area(triangles), ABSOLUTE_ERROR);
    }

    private static double area(final List<Triangle2D> triangles) {
        var sum = 0.0;
        for (final var triangle : triangles) {
            sum += Triangle2D.signedArea(triangle);
        }
        return sum;
    }

    /**
     * Regular grid with spacing 0.5 covering an L shape (the unit square [1,2]x[1,2] is missing from [0,2]x[0,2]).
     * The grid points inside the missing square are removed, except for its boundary.
     */
    private static List<Point2D> lCloud() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i <= 4; i++) {
            for (var j = 0; j <= 4; j++) {
                final var x = i * 0.5;
                final var y = j * 0.5;
                if (x > 1.0 && y > 1.0) {
                    continue;
                }
                points.add(new InhomogeneousPoint2D(x, y));
            }
        }
        return points;
    }

    /**
     * Regular grid with spacing 1 covering an L shape: the square [3,8]x[3,8] is removed from [0,8]x[0,8], keeping
     * its boundary points. The concavity is much larger than the automatic alpha.
     */
    private static List<Point2D> largeLCloud() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i <= 8; i++) {
            for (var j = 0; j <= 8; j++) {
                if (i > 3 && j > 3) {
                    continue;
                }
                points.add(new InhomogeneousPoint2D(i, j));
            }
        }
        return points;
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
