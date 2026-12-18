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
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class DelaunayTriangulator3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Ratio between areas on the plane z = 0.5 x + 0.25 y + 1 and their projection on the XY plane.
     */
    private static final double TILTED_AREA_FACTOR = Math.sqrt(1.0 + 0.5 * 0.5 + 0.25 * 0.25);

    @Test
    void getMethod_whenCreated_returnsExpectedMethod() {
        assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, new DelaunayTriangulator3D().getMethod());
    }

    @Test
    void triangulate_whenPlanarCloud_equalsPlanarResult() throws Exception {
        final var vertices = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        final var random = new java.util.Random(1);
        // convex hull ordered start so that Newell normal is well defined
        final double[][] hull = {{0, 0}, {4, 0}, {4, 4}, {0, 4}};
        for (final var h : hull) {
            vertices.add(rotated(h[0], h[1]));
            points2D.add(new InhomogeneousPoint2D(h[0], h[1]));
        }
        for (var i = 0; i < 20; i++) {
            final var x = 0.2 + 3.6 * random.nextDouble();
            final var y = 0.2 + 3.6 * random.nextDouble();
            vertices.add(rotated(x, y));
            points2D.add(new InhomogeneousPoint2D(x, y));
        }

        final var indices3D = new ArrayList<int[]>();
        final var triangles = new DelaunayTriangulator3D().triangulate(vertices, indices3D);
        final var indices2D = new ArrayList<int[]>();
        final var triangles2D = new DelaunayTriangulator2D().triangulate(points2D, indices2D);

        assertEquals(triangles2D.size(), triangles.size());
        assertEquals(edges(indices2D), edges(indices3D));
        assertUsesOriginalVertices(vertices, triangles, indices3D);
        final var area2D = 16.0;
        assertEquals(area2D, area(triangles), 1e-6);
        assertEquals(triangles.size(), new DelaunayTriangulator3D().triangulate(vertices).size());
    }

    @Test
    void triangulate_whenMildNonPlanarPolygon_returnsValidTriangulation() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(2, 0, 0.05),
                new InhomogeneousPoint3D(2, 2, 0), new InhomogeneousPoint3D(0, 2, 0.05));
        final var polygon = new Polygon3D(vertices);
        final var triangles = new DelaunayTriangulator3D().triangulate(polygon);
        assertEquals(2, triangles.size());
        assertEquals(4.0, area(triangles), 0.05);
    }

    @Test
    void triangulate_whenConcavePolygon_preservesPolygon() throws Exception {
        final var vertices = lShape();
        final var polygon = new Polygon3D(vertices);
        final var triangles = new DelaunayTriangulator3D().triangulate(polygon);
        final var factor = Math.sqrt(1.0 + 0.25 + 0.0625);
        assertEquals(3.0 * factor, area(triangles), 1e-6);
        assertEquals(4, triangles.size());
        // same result as the constrained triangulator
        assertEquals(new ConstrainedDelaunayTriangulator3D().triangulate(vertices).size(), triangles.size());
    }

    @Test
    void triangulate_whenConvexPolygon_coversPolygon() throws Exception {
        final var vertices = List.of(tilt(0, 0), tilt(2, 0), tilt(2, 2), tilt(0, 2));
        final var triangles = new DelaunayTriangulator3D().triangulate(new Polygon3D(vertices));
        assertEquals(2, triangles.size());
        assertEquals(4.0 * Math.sqrt(1.3125), area(triangles), 1e-6);
    }

    @Test
    void triangulate_whenInvalidInput_throwsException() {
        final var triangulator = new DelaunayTriangulator3D();
        final var tooFew = List.<Point3D>of(tilt(0, 0), tilt(1, 0));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(tooFew));
        final var colinear = List.<Point3D>of(tilt(0, 0), tilt(1, 1), tilt(2, 2), tilt(3, 3));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(colinear, null));
    }

    @Test
    void triangulate_whenPointOrderChanges_returnsSamePointSet() throws Exception {
        final var triangulator = new DelaunayTriangulator3D();
        // bow-tie order: Newell normal of this order is zero
        final var bowTie = List.of(tilt(0, 0), tilt(1, 1), tilt(1, 0), tilt(0, 1));
        final var square = List.of(tilt(0, 0), tilt(1, 0), tilt(1, 1), tilt(0, 1));
        final var bowTieTriangles = triangulator.triangulate(bowTie);
        final var squareTriangles = triangulator.triangulate(square);
        assertEquals(2, bowTieTriangles.size());
        assertEquals(area(squareTriangles), area(bowTieTriangles), ABSOLUTE_ERROR);

        // a random coplanar cloud gives the same area whatever its order
        final var random = new java.util.Random(7L);
        final var cloud = new ArrayList<Point3D>();
        for (var i = 0; i < 30; i++) {
            cloud.add(tilt(random.nextDouble(), random.nextDouble()));
        }
        final var shuffled = new ArrayList<>(cloud);
        java.util.Collections.shuffle(shuffled, random);
        assertEquals(area(triangulator.triangulate(cloud)), area(triangulator.triangulate(shuffled)),
                ABSOLUTE_ERROR);
    }

    /**
     * Checks that a convex polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConvexPolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new DelaunayTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new DelaunayTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new DelaunayTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new DelaunayTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    @Test
    void triangulate_whenThinPentagonOnTiltedPlane_returnsThreeTrianglesCoveringPolygon() throws Exception {
        final var vertices = List.of(onTiltedPlane(0, 0), onTiltedPlane(1, 0), onTiltedPlane(2, 0.01),
                onTiltedPlane(3, 0.03), onTiltedPlane(4, 0.06));
        final var expected = 0.05 * TILTED_AREA_FACTOR;
        final var triangulator = new DelaunayTriangulator3D();

        final var indices = new ArrayList<int[]>();
        final var fromList = triangulator.triangulate(vertices, indices);
        final var fromPolygon = triangulator.triangulate(new Polygon3D(vertices));

        assertEquals(3, fromList.size());
        assertEquals(3, indices.size());
        assertEquals(3, fromPolygon.size());
        assertEquals(expected, area(fromList), 1e-6 * expected);
        assertEquals(expected, area(fromPolygon), 1e-6 * expected);
    }

    @Test
    void triangulate_whenRandomThinCloudsOnTiltedPlane_totalAreaIsHullArea() throws Exception {
        final var random = new java.util.Random(126L);
        final var triangulator = new DelaunayTriangulator3D();

        for (final var height : new double[]{0.01, 0.001}) {
            for (var iter = 0; iter < 100; iter++) {
                final var n = 4 + random.nextInt(57);
                final var vertices = new ArrayList<Point3D>();
                final var flat = new ArrayList<double[]>();
                for (var k = 0; k < n; k++) {
                    final var x = random.nextDouble();
                    final var y = height * random.nextDouble();
                    vertices.add(onTiltedPlane(x, y));
                    flat.add(new double[]{x, y});
                }

                final var expected = hullArea(flat) * TILTED_AREA_FACTOR;
                final var triangles = triangulator.triangulate(vertices);

                assertEquals(expected, area(triangles), 1e-6 * expected);
            }
        }
    }

    private static double hullArea(final List<double[]> points) {
        final var sorted = new ArrayList<>(points);
        sorted.sort((p, q) -> p[0] != q[0] ? Double.compare(p[0], q[0]) : Double.compare(p[1], q[1]));
        final var hull = new ArrayList<double[]>();
        for (var i = 0; i < sorted.size(); i++) {
            while (hull.size() >= 2 && cross(hull.get(hull.size() - 2), hull.get(hull.size() - 1), sorted.get(i)) <= 0.0) {
                hull.remove(hull.size() - 1);
            }
            hull.add(sorted.get(i));
        }
        final var lower = hull.size() + 1;
        for (var i = sorted.size() - 2; i >= 0; i--) {
            while (hull.size() >= lower && cross(hull.get(hull.size() - 2), hull.get(hull.size() - 1), sorted.get(i)) <= 0.0) {
                hull.remove(hull.size() - 1);
            }
            hull.add(sorted.get(i));
        }
        hull.remove(hull.size() - 1);
        var sum = 0.0;
        for (var i = 0; i < hull.size(); i++) {
            final var p = hull.get(i);
            final var q = hull.get((i + 1) % hull.size());
            sum += p[0] * q[1] - q[0] * p[1];
        }
        return Math.abs(sum) / 2.0;
    }

    private static double cross(final double[] o, final double[] a, final double[] b) {
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    }

    private static Point3D tilt(final double x, final double y) {
        // plane z = 0.5 x + 0.25 y + 1
        return new InhomogeneousPoint3D(x, y, 0.5 * x + 0.25 * y + 1.0);
    }

    private static List<Point3D> lShape() {
        return List.of(tilt(0, 0), tilt(2, 0), tilt(2, 1), tilt(1, 1), tilt(1, 2), tilt(0, 2));
    }

    private static Point3D rotated(final double x, final double y) {
        // isometric embedding of the XY plane: e1 = (2, 1, 2) / 3, e2 = (-2, 2, 1) / 3 (orthonormal), origin (1, 1, 1)
        return new InhomogeneousPoint3D(1.0 + (2.0 * x - 2.0 * y) / 3.0, 1.0 + (x + 2.0 * y) / 3.0,
                1.0 + (2.0 * x + y) / 3.0);
    }

    private static double area(final List<Triangle3D> triangles) {
        var sum = 0.0;
        for (final var t : triangles) {
            sum += t.getArea();
        }
        return sum;
    }

    private static Set<Long> edges(final List<int[]> indices) {
        final var result = new HashSet<Long>();
        for (final var tri : indices) {
            for (var i = 0; i < 3; i++) {
                final var a = tri[i];
                final var b = tri[(i + 1) % 3];
                result.add((long) Math.min(a, b) * 1000 + Math.max(a, b));
            }
        }
        return result;
    }

    private static void assertBoundaryPreserved(final int n, final List<int[]> indices) {
        final var edges = edges(indices);
        for (var i = 0; i < n; i++) {
            final var j = (i + 1) % n;
            assertTrue(edges.contains((long) Math.min(i, j) * 1000 + Math.max(i, j)));
        }
    }

    private static void assertUsesOriginalVertices(final List<Point3D> vertices, final List<Triangle3D> triangles,
                                                   final List<int[]> indices) {
        assertEquals(indices.size(), triangles.size());
        for (var t = 0; t < triangles.size(); t++) {
            final var tv = triangles.get(t).getVertices();
            for (var k = 0; k < 3; k++) {
                assertSame(vertices.get(indices.get(t)[k]), tv.get(k));
            }
        }
    }

    /**
     * Builds a point lying on the plane z = 0.5 x + 0.25 y + 1.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @return point on the tilted plane.
     */
    private static Point3D onTiltedPlane(final double x, final double y) {
        return new InhomogeneousPoint3D(x, y, 0.5 * x + 0.25 * y + 1.0);
    }

    /**
     * Builds a convex polygon on a tilted plane.
     *
     * @return polygon vertices.
     */
    private static List<Point3D> convexTiltedPolygon() {
        return List.of(onTiltedPlane(0, 0), onTiltedPlane(2, 0), onTiltedPlane(3, 1.5), onTiltedPlane(1, 3),
                onTiltedPlane(-1, 1.5));
    }

    /**
     * Builds an L shaped concave polygon on a tilted plane.
     *
     * @return polygon vertices.
     */
    private static List<Point3D> concaveTiltedPolygon() {
        return List.of(onTiltedPlane(0, 0), onTiltedPlane(2, 0), onTiltedPlane(2, 1), onTiltedPlane(1, 1),
                onTiltedPlane(1, 2), onTiltedPlane(0, 2));
    }

    /**
     * Triangulates a polygon with indices and checks that indices are consistent with the triangles.
     *
     * @param triangulator triangulator to be used.
     * @param vertices     polygon vertices.
     * @param prefill      true to provide a pre-filled indices list.
     * @throws Exception if triangulation fails.
     */
    private static void assertPolygonIndices(final Triangulator3D triangulator, final List<Point3D> vertices,
                                             final boolean prefill) throws Exception {
        final var polygon = new Polygon3D(vertices);
        final var indices = new ArrayList<int[]>();
        if (prefill) {
            indices.add(new int[]{9, 9, 9});
            indices.add(new int[]{9, 9, 9});
        }
        final var triangles = triangulator.triangulate(polygon, indices);
        assertTrue(!triangles.isEmpty());
        assertEquals(triangles.size(), indices.size());
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        final var polygonVertices = polygon.getVertices();
        var area = 0.0;
        for (var i = 0; i < triangles.size(); i++) {
            assertEquals(3, indices.get(i).length);
            final var triangleVertices = triangles.get(i).getVertices();
            for (var k = 0; k < 3; k++) {
                assertSame(polygonVertices.get(indices.get(i)[k]), triangleVertices.get(k));
            }
            area += triangles.get(i).getArea();
        }
        assertEquals(Math.abs(polygon.getArea()), area, 1e-6);
    }
}
