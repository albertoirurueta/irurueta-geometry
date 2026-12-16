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
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class VanGoghTriangulator2DTest {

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
}
