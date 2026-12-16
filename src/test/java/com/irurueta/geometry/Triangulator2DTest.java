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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class Triangulator2DTest {

    private static final int MIN_SIDES = 3;
    private static final int MAX_SIDES = 12;

    private static final double MIN_RADIUS = 1.0;
    private static final double MAX_RADIUS = 10.0;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final double[] SCALES = {1.0, 1e-6, 1e6};

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(3, Triangulator2D.MIN_VERTICES);
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, Triangulator2D.DEFAULT_TRIANGULATOR_METHOD);
    }

    @Test
    void create_whenEachMethod_returnsTriangulatorWithExpectedMethod() {
        var triangulator = Triangulator2D.create();
        assertNotNull(triangulator);

        // check method correctness
        assertEquals(Triangulator2D.DEFAULT_TRIANGULATOR_METHOD, triangulator.getMethod());

        // create with method
        triangulator = Triangulator2D.create(TriangulatorMethod.VAN_GOGH_TRIANGULATOR);

        // check method correctness
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, triangulator.getMethod());
        assertInstanceOf(VanGoghTriangulator2D.class, triangulator);

        // every enum value is wired
        for (final var method : TriangulatorMethod.values()) {
            final var t = Triangulator2D.create(method);
            assertNotNull(t);
            if (method == TriangulatorMethod.CONVEX_HULL_TRIANGULATOR
                    || method == TriangulatorMethod.COCONE_TRIANGULATOR) {
                // these methods are served by the Delaunay triangulator in 2D
                assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, t.getMethod());
            } else {
                assertEquals(method, t.getMethod());
            }
        }

        triangulator = Triangulator2D.create(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR);
        assertInstanceOf(DelaunayTriangulator2D.class, triangulator);

        triangulator = Triangulator2D.create(TriangulatorMethod.COCONE_TRIANGULATOR);
        assertInstanceOf(DelaunayTriangulator2D.class, triangulator);

        triangulator = Triangulator2D.create(TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR);
        assertInstanceOf(AlphaShapeTriangulator2D.class, triangulator);

        triangulator = Triangulator2D.create(TriangulatorMethod.DELAUNAY_TRIANGULATOR);
        assertInstanceOf(DelaunayTriangulator2D.class, triangulator);

        triangulator = Triangulator2D.create(TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR);
        assertInstanceOf(ConstrainedDelaunayTriangulator2D.class, triangulator);

        triangulator = Triangulator2D.create(TriangulatorMethod.AUTOMATIC_TRIANGULATOR);
        assertInstanceOf(AutomaticTriangulator2D.class, triangulator);

        // default still Van Gogh
        assertInstanceOf(VanGoghTriangulator2D.class, Triangulator2D.create());
    }

    @Test
    void triangulate_whenValidPolygon_returnsExpectedTriangles() throws NotEnoughVerticesException, TriangulatorException {

        final var randomizer = new UniformRandomizer();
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

        final var triangulator = Triangulator2D.create();
        final var triangles1 = triangulator.triangulate(polygon);
        final var triangles2 = triangulator.triangulate(vertices);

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
    }

    /**
     * Checks that every method triangulates concave polygons (L and U shapes, in both orientations when supported)
     * preserving the boundary: triangle areas add up to the polygon area, triangle centroids are inside the
     * polygon and indices match the triangles.
     *
     * @param method triangulator method.
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @ParameterizedTest
    @EnumSource(TriangulatorMethod.class)
    void triangulate_whenConcavePolygonAndIndices_preservesBoundaryAndReturnsMatchingIndices(
            final TriangulatorMethod method) throws NotEnoughVerticesException, TriangulatorException {
        final var triangulator = Triangulator2D.create(method);

        // ear clipping only supports counter-clockwise polygons
        final var shapes = new ArrayList<List<Point2D>>();
        shapes.add(concaveVertices(0, 0, 4, 0, 4, 2, 2, 2, 2, 4, 0, 4));
        shapes.add(concaveVertices(0, 0, 5, 0, 5, 4, 4, 4, 4, 1, 1, 1, 1, 4, 0, 4));
        if (method != TriangulatorMethod.VAN_GOGH_TRIANGULATOR) {
            shapes.add(concaveVertices(0, 0, 0, 4, 2, 4, 2, 2, 4, 2, 4, 0));
            shapes.add(concaveVertices(0, 0, 0, 4, 1, 4, 1, 1, 4, 1, 4, 4, 5, 4, 5, 0));
        }
        for (final var shape : shapes) {
            final var polygon = new Polygon2D(shape);
            final var indices = new ArrayList<int[]>();
            indices.add(new int[]{-1, -1, -1});

            final var triangles = triangulator.triangulate(polygon, indices);

            assertFalse(triangles.isEmpty());
            assertEquals(triangles.size(), indices.size());
            var area = 0.0;
            for (var i = 0; i < triangles.size(); i++) {
                final var triangle = triangles.get(i);
                area += triangle.getArea();

                final var v = triangle.getVertices();
                final var centroid = new InhomogeneousPoint2D(
                        (v.get(0).getInhomX() + v.get(1).getInhomX() + v.get(2).getInhomX()) / 3.0,
                        (v.get(0).getInhomY() + v.get(1).getInhomY() + v.get(2).getInhomY()) / 3.0);
                assertTrue(isInside(shape, centroid));

                for (var k = 0; k < Triangle2D.NUM_VERTICES; k++) {
                    assertSame(shape.get(indices.get(i)[k]), v.get(k));
                }
            }
            assertEquals(polygon.getArea(), area, ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that every method gives the same index triangles for a polygon and any scaled copy of it, and that
     * triangle areas add up to the polygon area.
     *
     * @param method triangulator method.
     * @throws NotEnoughVerticesException if polygon cannot be built.
     * @throws TriangulatorException      if triangulation fails.
     */
    @ParameterizedTest
    @EnumSource(TriangulatorMethod.class)
    void triangulate_whenPolygonIsScaled_returnsSameTrianglesAtEveryScale(final TriangulatorMethod method)
            throws NotEnoughVerticesException, TriangulatorException {
        final var triangulator = Triangulator2D.create(method);

        for (final var shape : scaleInvariantShapes()) {
            Set<List<Integer>> expected = null;
            for (final var scale : SCALES) {
                final var polygon = new Polygon2D(scaledVertices(shape, scale));
                final var indices = new ArrayList<int[]>();
                final var triangles = triangulator.triangulate(polygon, indices);

                assertFalse(triangles.isEmpty());
                assertEquals(triangles.size(), indices.size());

                var area = 0.0;
                for (final var triangle : triangles) {
                    area += triangle.getArea();
                }
                assertEquals(polygon.getArea(), area, 1e-9 * scale * scale);

                final var current = toIndexSet(indices);
                if (expected == null) {
                    expected = current;
                } else {
                    assertEquals(expected, current);
                }
            }
        }
    }

    /**
     * Checks that every method rejects a polygon having 3 colinear vertices, both as list and as polygon.
     *
     * @param method triangulator method.
     * @throws NotEnoughVerticesException if polygon cannot be built.
     */
    @ParameterizedTest
    @EnumSource(TriangulatorMethod.class)
    void triangulate_whenThreeColinearVertices_throwsTriangulatorException(final TriangulatorMethod method)
            throws NotEnoughVerticesException {
        final var triangulator = Triangulator2D.create(method);

        for (final var scale : SCALES) {
            final var vertices = concaveVertices(0, 0, scale, 0, 2.0 * scale, 0);
            assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));

            final var polygon = new Polygon2D(vertices);
            assertThrows(TriangulatorException.class, () -> triangulator.triangulate(polygon));
        }
    }

    /**
     * Counter-clockwise shapes used to check scale invariance.
     *
     * @return shapes as flat x, y coordinates.
     */
    private static List<double[]> scaleInvariantShapes() {
        final var result = new ArrayList<double[]>();
        // square
        result.add(new double[]{0, 0, 4, 0, 4, 4, 0, 4});
        // irregular convex hexagon
        result.add(new double[]{0, 0, 4, 0.3, 5.2, 2.1, 3.9, 4.4, 1.2, 4.1, -0.7, 2.2});
        // L shape
        result.add(new double[]{0, 0, 4, 0, 4, 2, 2, 2, 2, 4, 0, 4});
        // U shape
        result.add(new double[]{0, 0, 5, 0, 5, 4, 4, 4, 4, 1, 1, 1, 1, 4, 0, 4});
        // irregular concave shape
        result.add(new double[]{0, 0, 4, 0.3, 3.1, 1.2, 4.2, 3.7, 1.9, 2.1, 0.4, 3.3});
        return result;
    }

    /**
     * Scales flat coordinates and builds the vertices.
     *
     * @param coordinates x, y pairs.
     * @param scale       scale factor.
     * @return list of vertices.
     */
    private static List<Point2D> scaledVertices(final double[] coordinates, final double scale) {
        final var scaled = new double[coordinates.length];
        for (var i = 0; i < coordinates.length; i++) {
            scaled[i] = coordinates[i] * scale;
        }
        return concaveVertices(scaled);
    }

    /**
     * Converts index triples into a set of triangles ignoring triangle and vertex order.
     *
     * @param indices index triples.
     * @return set of sorted index triples.
     */
    private static Set<List<Integer>> toIndexSet(final List<int[]> indices) {
        final var result = new HashSet<List<Integer>>();
        for (final var triple : indices) {
            final var sorted = triple.clone();
            Arrays.sort(sorted);
            result.add(List.of(sorted[0], sorted[1], sorted[2]));
        }
        return result;
    }

    /**
     * Ray casting point in polygon test, valid for any polygon orientation.
     *
     * @param polygon polygon vertices.
     * @param point   point to be checked.
     * @return true if point is inside polygon.
     */
    private static boolean isInside(final List<Point2D> polygon, final Point2D point) {
        var inside = false;
        final var n = polygon.size();
        var j = n - 1;
        for (var i = 0; i < n; i++) {
            final var pi = polygon.get(i);
            final var pj = polygon.get(j);
            if ((pi.getInhomY() > point.getInhomY()) != (pj.getInhomY() > point.getInhomY())
                    && point.getInhomX() < (pj.getInhomX() - pi.getInhomX()) * (point.getInhomY() - pi.getInhomY())
                    / (pj.getInhomY() - pi.getInhomY()) + pi.getInhomX()) {
                inside = !inside;
            }
            j = i;
        }
        return inside;
    }

    /**
     * Builds polygon vertices from flat coordinates.
     *
     * @param coordinates x, y pairs.
     * @return list of vertices.
     */
    private static List<Point2D> concaveVertices(final double... coordinates) {
        final var result = new ArrayList<Point2D>();
        for (var i = 0; i < coordinates.length; i += 2) {
            result.add(new InhomogeneousPoint2D(coordinates[i], coordinates[i + 1]));
        }
        return result;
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
}
