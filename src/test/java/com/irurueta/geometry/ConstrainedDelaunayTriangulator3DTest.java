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

class ConstrainedDelaunayTriangulator3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void getMethod_whenCreated_returnsExpectedMethod() {
        assertEquals(TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                new ConstrainedDelaunayTriangulator3D().getMethod());
    }

    @Test
    void triangulate_whenConcaveTiltedPolygon_coversPolygon() throws Exception {
        final var vertices = lShape();
        final var indices = new ArrayList<int[]>();
        final var triangles = new ConstrainedDelaunayTriangulator3D().triangulate(vertices, indices);
        assertEquals(4, triangles.size());
        assertEquals(3.0 * Math.sqrt(1.3125), area(triangles), 1e-6);
        assertBoundaryPreserved(vertices.size(), indices);
        assertUsesOriginalVertices(vertices, triangles, indices);
        assertEquals(4, new ConstrainedDelaunayTriangulator3D().triangulate(new Polygon3D(vertices)).size());
        assertEquals(4, new ConstrainedDelaunayTriangulator3D().triangulate(vertices).size());
    }

    @Test
    void triangulate_whenNonPlanarPolygon_returnsValidTriangulation() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(3, 0, 0.1),
                new InhomogeneousPoint3D(3, 2, 0), new InhomogeneousPoint3D(2, 2, 0.1),
                new InhomogeneousPoint3D(2, 1, 0), new InhomogeneousPoint3D(1, 1, 0.1),
                new InhomogeneousPoint3D(1, 2, 0), new InhomogeneousPoint3D(0, 2, 0.1));
        final var indices = new ArrayList<int[]>();
        final var triangles = new ConstrainedDelaunayTriangulator3D().triangulate(vertices, indices);
        assertEquals(6, triangles.size());
        assertBoundaryPreserved(vertices.size(), indices);
        assertEquals(5.0, area(triangles), 0.1);
    }

    @Test
    void triangulate_whenInvalidInput_throwsException() {
        final var triangulator = new ConstrainedDelaunayTriangulator3D();
        final var tooFew = List.<Point3D>of(tilt(0, 0), tilt(1, 0));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(tooFew));
        final var colinear = List.<Point3D>of(tilt(0, 0), tilt(1, 1), tilt(2, 2));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(colinear, null));
    }

    /**
     * Checks that a convex polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConvexPolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new ConstrainedDelaunayTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new ConstrainedDelaunayTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new ConstrainedDelaunayTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new ConstrainedDelaunayTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    private static Point3D tilt(final double x, final double y) {
        // plane z = 0.5 x + 0.25 y + 1
        return new InhomogeneousPoint3D(x, y, 0.5 * x + 0.25 * y + 1.0);
    }

    private static List<Point3D> lShape() {
        return List.of(tilt(0, 0), tilt(2, 0), tilt(2, 1), tilt(1, 1), tilt(1, 2), tilt(0, 2));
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
