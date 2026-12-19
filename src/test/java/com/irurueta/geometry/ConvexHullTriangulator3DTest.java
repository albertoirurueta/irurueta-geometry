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
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ConvexHullTriangulator3D}.
 */
class ConvexHullTriangulator3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void getMethod_whenCreated_returnsConvexHullMethod() {
        assertEquals(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR, new ConvexHullTriangulator3D().getMethod());
    }

    @Test
    void triangulate_whenRandomClouds_returnsClosedOutwardConvexSurface() throws Exception {
        for (var seed = 1; seed <= 5; seed++) {
            final var vertices = randomCloud(seed, 60);
            final var indices = new ArrayList<int[]>();
            final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

            assertEquals(triangles.size(), indices.size());
            assertUsesOriginalVertices(vertices, triangles, indices);
            assertAllPointsBehindFaces(vertices, triangles);
            assertClosedSurface(indices);
            assertEuler(indices);
            assertTrue(signedVolume(triangles) > 0.0);
        }
    }

    @Test
    void triangulate_whenRandomCloud_volumeEqualsSumOfTetrahedraVolumes() throws Exception {
        final var vertices = randomCloud(11, 80);
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices);

        final var tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(vertices);
        var sum = 0.0;
        for (final var tetrahedron : tetrahedralization.tetrahedra()) {
            final var a = vertices.get(tetrahedron[0]);
            final var b = vertices.get(tetrahedron[1]);
            final var c = vertices.get(tetrahedron[2]);
            final var d = vertices.get(tetrahedron[3]);
            sum += triple(sub(a, d), sub(b, d), sub(c, d)) / 6.0;
        }

        assertEquals(sum, signedVolume(triangles), 1e-8);
    }

    @Test
    void triangulate_whenCubeWithInteriorPointAndDuplicate_returnsTwelveTriangles() throws Exception {
        final var vertices = new ArrayList<Point3D>();
        for (var i = 0; i < 8; i++) {
            vertices.add(new InhomogeneousPoint3D(i & 1, (i >> 1) & 1, (i >> 2) & 1));
        }
        vertices.add(new InhomogeneousPoint3D(0.5, 0.5, 0.5));
        vertices.add(new InhomogeneousPoint3D(1.0, 1.0, 1.0));

        final var indices = new ArrayList<int[]>();
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        assertEquals(12, triangles.size());
        assertEquals(1.0, signedVolume(triangles), ABSOLUTE_ERROR);
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(6.0, area, ABSOLUTE_ERROR);
        for (final var face : indices) {
            for (final var index : face) {
                assertTrue(index < 8);
            }
        }
        assertAllPointsBehindFaces(vertices, triangles);
    }

    @Test
    void triangulate_whenSphereSamples_returnsAllPointsAsHullVertices() throws Exception {
        final var n = 50;
        final var vertices = new ArrayList<Point3D>();
        final var golden = Math.PI * (3.0 - Math.sqrt(5.0));
        for (var i = 0; i < n; i++) {
            final var z = 1.0 - 2.0 * (i + 0.5) / n;
            final var r = Math.sqrt(1.0 - z * z);
            final var theta = golden * i;
            vertices.add(new InhomogeneousPoint3D(r * Math.cos(theta), r * Math.sin(theta), z));
        }

        final var indices = new ArrayList<int[]>();
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        assertEquals(2 * n - 4, triangles.size());
        assertEuler(indices);
        assertClosedSurface(indices);
        assertTrue(signedVolume(triangles) > 0.0);
        assertAllPointsBehindFaces(vertices, triangles);
    }

    @Test
    void triangulate_whenDuplicatedPoints_usesFirstOccurrence() throws Exception {
        final var vertices = new ArrayList<>(randomCloud(3, 30));
        final var original = vertices.size();
        for (var i = 0; i < original; i++) {
            vertices.add(new InhomogeneousPoint3D(vertices.get(i).getInhomX(), vertices.get(i).getInhomY(),
                    vertices.get(i).getInhomZ()));
        }

        final var indices = new ArrayList<int[]>();
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        for (final var face : indices) {
            for (final var index : face) {
                assertTrue(index < original);
            }
        }
        assertUsesOriginalVertices(vertices, triangles, indices);
        assertClosedSurface(indices);
        assertEquals(triangles.size(), new ConvexHullTriangulator3D().triangulate(vertices.subList(0, original))
                .size());
    }

    @Test
    void triangulate_whenCoplanarPoints_fallsBackToDelaunay() throws Exception {
        final var random = new Random(5);
        final var vertices = new ArrayList<Point3D>();
        for (var i = 0; i < 20; i++) {
            vertices.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(), 0.0));
        }

        final var indices = new ArrayList<int[]>();
        final var expectedIndices = new ArrayList<int[]>();
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);
        final var expected = new DelaunayTriangulator3D().triangulate(vertices, expectedIndices);

        assertEquals(expected.size(), triangles.size());
        assertEquals(expectedIndices.size(), indices.size());
        for (var i = 0; i < indices.size(); i++) {
            assertEquals(List.of(expectedIndices.get(i)[0], expectedIndices.get(i)[1], expectedIndices.get(i)[2]),
                    List.of(indices.get(i)[0], indices.get(i)[1], indices.get(i)[2]));
        }
    }

    @Test
    void triangulate_whenThreePoints_fallsBackToDelaunay() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, 0),
                new InhomogeneousPoint3D(0, 1, 0));
        final var indices = new ArrayList<int[]>();

        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        assertEquals(1, triangles.size());
        assertEquals(1, indices.size());
        assertEquals(0.5, triangles.get(0).getArea(), 1e-12);
    }

    @Test
    void triangulate_whenLessThanThreePoints_throwsTriangulatorException() {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, 0));
        final var triangulator = new ConvexHullTriangulator3D();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenIndicesProvidedWithPreviousContent_clearsThem() throws Exception {
        final var vertices = randomCloud(7, 20);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});

        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        assertEquals(triangles.size(), indices.size());
        for (final var face : indices) {
            for (final var index : face) {
                assertTrue(index >= 0 && index < vertices.size());
            }
        }
        assertEquals(triangles.size(), new ConvexHullTriangulator3D().triangulate(vertices, null).size());
    }

    @Test
    void triangulate_whenPolygon_delegatesToConstrainedDelaunay() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(2, 0, 0),
                new InhomogeneousPoint3D(2, 1, 0), new InhomogeneousPoint3D(1, 1, 0),
                new InhomogeneousPoint3D(1, 2, 0), new InhomogeneousPoint3D(0, 2, 0));
        final var polygon = new Polygon3D(vertices);

        final var triangles = new ConvexHullTriangulator3D().triangulate(polygon);
        final var expected = new ConstrainedDelaunayTriangulator3D().triangulate(polygon);

        assertEquals(expected.size(), triangles.size());
        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(3.0, area, ABSOLUTE_ERROR);
    }

    @Test
    void boundaryFaces_whenSingleTetrahedronKept_returnsFourOutwardFaces() throws Exception {
        final var vertices = randomCloud(2, 15);
        final var tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(vertices);
        final var tetrahedron = tetrahedralization.tetrahedra().get(0);

        final var faces = ConvexHullTriangulator3D.boundaryFaces(tetrahedralization, t -> t == 0);

        assertEquals(4, faces.size());
        final var triangles = new ArrayList<Triangle3D>();
        for (final var face : faces) {
            triangles.add(new Triangle3D(vertices.get(face[0]), vertices.get(face[1]), vertices.get(face[2])));
        }
        final var a = vertices.get(tetrahedron[0]);
        final var b = vertices.get(tetrahedron[1]);
        final var c = vertices.get(tetrahedron[2]);
        final var d = vertices.get(tetrahedron[3]);
        assertEquals(triple(sub(a, d), sub(b, d), sub(c, d)) / 6.0, signedVolume(triangles), 1e-12);
    }

    @Test
    void boundaryFaces_whenNoTetrahedronKept_returnsEmpty() throws Exception {
        final var tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(randomCloud(2, 15));

        assertTrue(ConvexHullTriangulator3D.boundaryFaces(tetrahedralization, t -> false).isEmpty());
        assertNotNull(ConvexHullTriangulator3D.boundaryFaces(tetrahedralization, null));
    }

    /**
     * Checks that a convex polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConvexPolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new ConvexHullTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new ConvexHullTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new ConvexHullTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new ConvexHullTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    /**
     * Nearly coplanar points of the issue never give an empty hull: down to 1e-12 it is a closed, outward surface of
     * 4 triangles, and at 1e-13 the flat fallback is used.
     */
    @Test
    void triangulate_whenNearlyCoplanarPointsOfIssue_returnsClosedHullOrFlatFallback() throws Exception {
        for (var exponent = 1; exponent <= 13; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var vertices = issuePoints(h);

            final var withoutIndices = new ConvexHullTriangulator3D().triangulate(vertices);
            final var indices = new ArrayList<int[]>();
            final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

            assertFalse(withoutIndices.isEmpty(), "empty for h = " + h);
            assertFalse(triangles.isEmpty(), "empty with indices for h = " + h);
            assertEquals(triangles.size(), indices.size());
            assertEquals(triangles.size(), withoutIndices.size());
            if (exponent <= 12) {
                assertEquals(4, triangles.size(), "triangles for h = " + h);
                assertClosedSurface(indices);
                assertEuler(indices);
                assertUsesOriginalVertices(vertices, triangles, indices);
                assertNoPointInFrontOfFaces(vertices, triangles, 1e-3 * h + 1e-15);
                final var expected = h / 3.0;
                assertEquals(expected, signedVolume(triangles), 1e-6 * expected, "volume for h = " + h);
            } else {
                final var expectedIndices = new ArrayList<int[]>();
                final var expected = new DelaunayTriangulator3D().triangulate(vertices, expectedIndices);
                assertEquals(expected.size(), triangles.size());
                assertEquals(faceKeys(expectedIndices), faceKeys(indices));
            }
        }
    }

    /**
     * The pyramid of the documentation page (unit square and a fifth point above its centre) has 6 triangles from
     * 1e-3 to 1e-11 and 4 flat ones at 1e-12 and 1e-13.
     */
    @Test
    void triangulate_whenFlatPyramid_returnsSixTrianglesOrFourFlatOnes() throws Exception {
        for (var exponent = 3; exponent <= 13; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0),
                    new InhomogeneousPoint3D(1, 0, 0), new InhomogeneousPoint3D(1, 1, 0),
                    new InhomogeneousPoint3D(0, 1, 0), new InhomogeneousPoint3D(0.5, 0.5, h));

            final var indices = new ArrayList<int[]>();
            final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

            if (exponent <= 11) {
                assertEquals(6, triangles.size(), "triangles for h = " + h);
                assertClosedSurface(indices);
                assertEuler(indices);
                assertNoPointInFrontOfFaces(vertices, triangles, 1e-3 * h + 1e-15);
                final var expected = h / 3.0;
                assertEquals(expected, signedVolume(triangles), 1e-6 * expected, "volume for h = " + h);
            } else {
                assertEquals(4, triangles.size(), "triangles for h = " + h);
            }
        }
    }

    /**
     * In dense, nearly flat clouds the engine keeps some tetrahedra, but the repair of the hull does not end because
     * of rounding errors: the hull must be found anyway.
     */
    @Test
    void triangulate_whenDenseNearlyFlatCloud_returnsClosedSurface() throws Exception {
        final var height = 1e-9;
        final var random = new Random(1L);
        final var vertices = new ArrayList<Point3D>();
        for (var i = 0; i < 1000; i++) {
            vertices.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(),
                    height * random.nextDouble()));
        }

        final var indices = new ArrayList<int[]>();
        final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

        assertClosedSurface(indices);
        assertEuler(indices);
        assertTrue(signedVolume(triangles) > 0.0);
        assertNoPointInFrontOfFaces(vertices, triangles, 1e-3 * height);
    }

    /**
     * Random clouds of 30 points with a tiny height give closed surfaces with a positive volume.
     */
    @Test
    void triangulate_whenNearlyFlatRandomClouds_returnsClosedSurfaceWithPositiveVolume() throws Exception {
        for (final var h : new double[]{1e-6, 1e-9, 1e-11}) {
            for (var seed = 1; seed <= 3; seed++) {
                final var random = new Random(seed);
                final var vertices = new ArrayList<Point3D>();
                for (var i = 0; i < 30; i++) {
                    vertices.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(),
                            h * random.nextDouble()));
                }

                final var indices = new ArrayList<int[]>();
                final var triangles = new ConvexHullTriangulator3D().triangulate(vertices, indices);

                assertFalse(triangles.isEmpty(), "empty for h = " + h);
                assertClosedSurface(indices);
                assertEuler(indices);
                assertTrue(signedVolume(triangles) > 0.0, "volume for h = " + h);
                assertNoPointInFrontOfFaces(vertices, triangles, 1e-3 * h + 1e-15);
            }
        }
    }

    private static List<Point3D> randomCloud(final long seed, final int n) {
        final var random = new Random(seed);
        final var result = new ArrayList<Point3D>(n);
        for (var i = 0; i < n; i++) {
            result.add(new InhomogeneousPoint3D(random.nextDouble() * 4.0 - 2.0, random.nextDouble() * 4.0 - 2.0,
                    random.nextDouble() * 4.0 - 2.0));
        }
        return result;
    }

    private static void assertUsesOriginalVertices(final List<Point3D> vertices, final List<Triangle3D> triangles,
                                                   final List<int[]> indices) {
        for (var i = 0; i < triangles.size(); i++) {
            assertTrue(triangles.get(i).getVertex1() == vertices.get(indices.get(i)[0]));
            assertTrue(triangles.get(i).getVertex2() == vertices.get(indices.get(i)[1]));
            assertTrue(triangles.get(i).getVertex3() == vertices.get(indices.get(i)[2]));
        }
    }

    private static void assertAllPointsBehindFaces(final List<Point3D> vertices, final List<Triangle3D> triangles) {
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            final var normal = cross(sub(triangle.getVertex2(), a), sub(triangle.getVertex3(), a));
            final var norm = Math.sqrt(dot(normal, normal));
            for (final var p : vertices) {
                assertTrue(dot(normal, sub(p, a)) / norm <= ABSOLUTE_ERROR);
            }
        }
    }

    private static void assertClosedSurface(final List<int[]> indices) {
        final var counts = new HashMap<List<Integer>, Integer>();
        for (final var face : indices) {
            for (var i = 0; i < 3; i++) {
                final var from = face[i];
                final var to = face[(i + 1) % 3];
                // directed edges must be used exactly once each, and their reverse exactly once
                counts.merge(List.of(from, to), 1, Integer::sum);
            }
        }
        for (final var entry : counts.entrySet()) {
            assertEquals(1, entry.getValue());
            assertEquals(1, counts.getOrDefault(List.of(entry.getKey().get(1), entry.getKey().get(0)), 0));
        }
    }

    private static void assertEuler(final List<int[]> indices) {
        final var vertices = new HashSet<Integer>();
        final var edges = new HashSet<List<Integer>>();
        for (final var face : indices) {
            for (var i = 0; i < 3; i++) {
                vertices.add(face[i]);
                final var a = face[i];
                final var b = face[(i + 1) % 3];
                edges.add(List.of(Math.min(a, b), Math.max(a, b)));
            }
        }
        assertEquals(2, vertices.size() - edges.size() + indices.size());
    }

    private static double signedVolume(final List<Triangle3D> triangles) {
        var volume = 0.0;
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            volume += dot(new double[]{a.getInhomX(), a.getInhomY(), a.getInhomZ()},
                    cross(sub(triangle.getVertex2(), a), sub(triangle.getVertex3(), a))) / 6.0;
        }
        return volume;
    }

    private static double[] sub(final Point3D p, final Point3D q) {
        return new double[]{p.getInhomX() - q.getInhomX(), p.getInhomY() - q.getInhomY(),
                p.getInhomZ() - q.getInhomZ()};
    }

    private static double[] cross(final double[] u, final double[] v) {
        return new double[]{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    }

    private static double dot(final double[] u, final double[] v) {
        return u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    }

    private static double triple(final double[] u, final double[] v, final double[] w) {
        return dot(u, cross(v, w));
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
    private static List<Point3D> issuePoints(final double h) {
        return List.of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, h),
                new InhomogeneousPoint3D(1, 1, 0), new InhomogeneousPoint3D(0, 1, h),
                new InhomogeneousPoint3D(0.5, 0.4, h / 2.0));
    }

    private static void assertNoPointInFrontOfFaces(final List<Point3D> vertices, final List<Triangle3D> triangles,
                                                    final double tolerance) {
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            final var normal = cross(sub(triangle.getVertex2(), a), sub(triangle.getVertex3(), a));
            final var norm = Math.sqrt(dot(normal, normal));
            for (final var p : vertices) {
                assertTrue(dot(normal, sub(p, a)) / norm <= tolerance);
            }
        }
    }

    private static Set<List<Integer>> faceKeys(final List<int[]> indices) {
        final var result = new HashSet<List<Integer>>();
        for (final var face : indices) {
            final var key = new ArrayList<>(List.of(face[0], face[1], face[2]));
            Collections.sort(key);
            result.add(key);
        }
        return result;
    }
}
