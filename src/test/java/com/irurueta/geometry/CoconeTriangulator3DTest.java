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
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link CoconeTriangulator3D}.
 */
class CoconeTriangulator3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final double TORUS_MAJOR_RADIUS = 2.0;

    private static final double TORUS_MINOR_RADIUS = 0.7;

    @Test
    void getMethod_whenCreated_returnsCocone() {
        assertEquals(TriangulatorMethod.COCONE_TRIANGULATOR, new CoconeTriangulator3D().getMethod());
    }

    @Test
    void triangulate_whenSphereSamples_returnsClosedManifoldOfGenusZero() throws TriangulatorException {
        final var vertices = sphereSamples(400);
        final var indices = new ArrayList<int[]>();

        final var triangles = new CoconeTriangulator3D().triangulate(vertices, indices);

        assertEquals(triangles.size(), indices.size());
        assertClosedManifold(indices);
        assertEquals(0, genus(indices));
        // most of the samples are on the reconstructed surface
        assertTrue(usedVertices(indices).size() > 0.95 * vertices.size());
    }

    @Test
    void triangulate_whenSphereSamples_trianglesAreCloseToSurfaceAndOutward() throws TriangulatorException {
        final var triangles = new CoconeTriangulator3D().triangulate(sphereSamples(400));

        for (final var triangle : triangles) {
            final var centroid = centroid(triangle);
            final var norm = norm(centroid);
            assertEquals(1.0, norm, 0.05);
            final var normal = normal(triangle);
            assertTrue(dot(normal, centroid) > 0.0);
        }
        final var volume = signedVolume(triangles);
        assertEquals(4.0 / 3.0 * Math.PI, volume, 0.4);
    }

    @Test
    void triangulate_whenTorusSamples_returnsClosedManifoldOfGenusOne() throws TriangulatorException {
        final var vertices = torusSamples();
        final var indices = new ArrayList<int[]>();

        final var triangles = new CoconeTriangulator3D().triangulate(vertices, indices);

        assertClosedManifold(indices);
        assertEquals(1, genus(indices));
        for (final var triangle : triangles) {
            final var centroid = centroid(triangle);
            assertEquals(0.0, torusDistance(centroid), 0.08);
        }
    }

    @Test
    void triangulate_whenTorusSamples_isOutwardOriented() throws TriangulatorException {
        final var triangles = new CoconeTriangulator3D().triangulate(torusSamples());

        final var expected = 2.0 * Math.PI * Math.PI * TORUS_MAJOR_RADIUS * TORUS_MINOR_RADIUS * TORUS_MINOR_RADIUS;
        assertEquals(expected, signedVolume(triangles), 0.1 * expected);
        for (final var triangle : triangles) {
            final var c = centroid(triangle);
            final var rho = Math.hypot(c[0], c[1]);
            final var tube = new double[]{c[0] - TORUS_MAJOR_RADIUS * c[0] / rho,
                    c[1] - TORUS_MAJOR_RADIUS * c[1] / rho, c[2]};
            assertTrue(dot(normal(triangle), tube) > 0.0);
        }
    }

    @Test
    void triangulate_whenInteriorPointsPresent_ignoresThem() throws TriangulatorException {
        final var vertices = sphereSamples(300);
        final var surfaceCount = vertices.size();
        final var random = new Random(3);
        for (var i = 0; i < 20; i++) {
            vertices.add(new InhomogeneousPoint3D(0.3 * (random.nextDouble() - 0.5),
                    0.3 * (random.nextDouble() - 0.5), 0.3 * (random.nextDouble() - 0.5)));
        }
        final var indices = new ArrayList<int[]>();

        new CoconeTriangulator3D().triangulate(vertices, indices);

        assertClosedManifold(indices);
        for (final var index : usedVertices(indices)) {
            assertTrue(index < surfaceCount);
        }
    }

    @Test
    void triangulate_whenIndicesProvided_usesOriginalInstancesAndClearsPreviousContent()
            throws TriangulatorException {
        final var vertices = sphereSamples(200);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{-1, -1, -1});

        final var triangles = new CoconeTriangulator3D().triangulate(vertices, indices);

        assertEquals(triangles.size(), indices.size());
        for (var i = 0; i < triangles.size(); i++) {
            final var face = indices.get(i);
            assertSame(vertices.get(face[0]), triangles.get(i).getVertex1());
            assertSame(vertices.get(face[1]), triangles.get(i).getVertex2());
            assertSame(vertices.get(face[2]), triangles.get(i).getVertex3());
        }
    }

    @Test
    void triangulate_whenDuplicatedPoints_mergesThem() throws TriangulatorException {
        final var vertices = sphereSamples(200);
        final var duplicatedCount = vertices.size();
        for (var i = 0; i < 10; i++) {
            vertices.add(new InhomogeneousPoint3D(vertices.get(i).getInhomX(), vertices.get(i).getInhomY(),
                    vertices.get(i).getInhomZ()));
        }
        final var indices = new ArrayList<int[]>();

        new CoconeTriangulator3D().triangulate(vertices, indices);

        assertClosedManifold(indices);
        for (final var index : usedVertices(indices)) {
            assertTrue(index < duplicatedCount);
        }
    }

    @Test
    void triangulate_whenWithoutIndices_returnsSameAsWithIndices() throws TriangulatorException {
        final var vertices = sphereSamples(200);
        final var indices = new ArrayList<int[]>();
        final var triangulator = new CoconeTriangulator3D();

        final var withIndices = triangulator.triangulate(vertices, indices);
        final var withoutIndices = triangulator.triangulate(vertices);

        assertEquals(withIndices.size(), withoutIndices.size());
        assertNotSame(withIndices, withoutIndices);
    }

    @Test
    void extractSurface_whenRegionTouchesItselfAtAVertex_repairsItIntoClosedManifold() throws Exception {
        final var tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(randomCloud(0, 60));
        final var tetrahedra = tetrahedralization.tetrahedra();
        final var outside = new boolean[tetrahedra.size()];
        Arrays.fill(outside, true);
        // keep two tetrahedra sharing exactly one vertex: their boundary is pinched at that vertex
        var found = false;
        for (var a = 0; a < tetrahedra.size() && !found; a++) {
            for (var b = a + 1; b < tetrahedra.size() && !found; b++) {
                if (sharedVertices(tetrahedra.get(a), tetrahedra.get(b)) == 1) {
                    outside[a] = false;
                    outside[b] = false;
                    found = true;
                }
            }
        }
        assertTrue(found);

        final var faces = CoconeTriangulator3D.extractSurface(tetrahedra, tetrahedralization.neighbours(), outside);

        assertClosedManifold(faces);
        assertTrue(faces.size() > 8);
    }

    @Test
    void extractSurface_whenEverythingIsOutside_throwsTriangulatorException() throws Exception {
        final var tetrahedralization = new DelaunayTetrahedralizer3D().tetrahedralize(randomCloud(0, 20));
        final var tetrahedra = tetrahedralization.tetrahedra();
        final var outside = new boolean[tetrahedra.size()];
        Arrays.fill(outside, true);
        final var neighbours = tetrahedralization.neighbours();

        assertThrows(TriangulatorException.class,
                () -> CoconeTriangulator3D.extractSurface(tetrahedra, neighbours, outside));
    }

    @Test
    void triangulate_whenNoSurfaceCanBeReconstructed_throwsTriangulatorException() {
        final var vertices = randomCloud(16, 20);
        final var triangulator = new CoconeTriangulator3D();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenJitteredSphereSamples_returnsClosedManifoldOfGenusZero() throws TriangulatorException {
        final var random = new Random(11);
        final var vertices = new ArrayList<Point3D>();
        for (final var point : sphereSamples(500)) {
            final var scale = 1.0 + 0.02 * (random.nextDouble() - 0.5);
            vertices.add(new InhomogeneousPoint3D(scale * point.getInhomX(), scale * point.getInhomY(),
                    scale * point.getInhomZ()));
        }
        final var indices = new ArrayList<int[]>();

        new CoconeTriangulator3D().triangulate(vertices, indices);

        assertClosedManifold(indices);
        assertEquals(0, genus(indices));
    }

    @Test
    void triangulate_whenCoplanarPoints_fallsBackToDelaunay() throws TriangulatorException {
        final var random = new Random(5);
        final var vertices = new ArrayList<Point3D>();
        for (var i = 0; i < 20; i++) {
            vertices.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(), 0.0));
        }

        final var triangles = new CoconeTriangulator3D().triangulate(vertices);
        final var expected = new DelaunayTriangulator3D().triangulate(vertices);

        assertEquals(expected.size(), triangles.size());
    }

    @Test
    void triangulate_whenVoronoiDiagramFails_throwsTriangulatorExceptionWithCause() {
        final var vertices = new ArrayList<Point3D>();
        vertices.add(new InhomogeneousPoint3D(0, 0, 0));
        vertices.add(new InhomogeneousPoint3D(1, 0, 0));
        vertices.add(new InhomogeneousPoint3D(0, 1, 0));
        vertices.add(new InhomogeneousPoint3D(0, 0, 1));
        vertices.add(new HomogeneousPoint3D(1, 1, 1, 0));
        final var triangulator = new CoconeTriangulator3D();

        final var e = assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
        assertInstanceOf(VoronoiException.class, e.getCause());
    }

    @Test
    void triangulate_whenLessThanThreePoints_throwsTriangulatorException() {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, 0));
        final var triangulator = new CoconeTriangulator3D();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenPolygon_delegatesToConstrainedDelaunay() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(2, 0, 0),
                new InhomogeneousPoint3D(2, 1, 0), new InhomogeneousPoint3D(1, 1, 0),
                new InhomogeneousPoint3D(1, 2, 0), new InhomogeneousPoint3D(0, 2, 0));
        final var polygon = new Polygon3D(vertices);

        final var triangles = new CoconeTriangulator3D().triangulate(polygon);

        var area = 0.0;
        for (final var triangle : triangles) {
            area += triangle.getArea();
        }
        assertEquals(3.0, area, ABSOLUTE_ERROR);
    }

    /**
     * Checks that a convex polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConvexPolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new CoconeTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new CoconeTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new CoconeTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new CoconeTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    /**
     * Five nearly coplanar points do not sample a surface: a {@link TriangulatorException} is thrown, not caused by
     * a {@link VoronoiException}, down to 1e-12. At 1e-13 the flat fallback is returned.
     */
    @Test
    void triangulate_whenNearlyCoplanarPointsOfIssue_throwsTriangulatorExceptionOrFallsBackToFlat()
            throws TriangulatorException {
        for (var exponent = 1; exponent <= 13; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0),
                    new InhomogeneousPoint3D(1, 0, h), new InhomogeneousPoint3D(1, 1, 0),
                    new InhomogeneousPoint3D(0, 1, h), new InhomogeneousPoint3D(0.5, 0.4, h / 2.0));
            final var triangulator = new CoconeTriangulator3D();

            if (exponent <= 12) {
                final var exception = assertThrows(TriangulatorException.class,
                        () -> triangulator.triangulate(vertices), "h = " + h);
                assertFalse(exception.getCause() instanceof VoronoiException, "cause for h = " + h);
            } else {
                final var triangles = triangulator.triangulate(vertices);
                final var expected = new DelaunayTriangulator3D().triangulate(vertices);
                assertFalse(triangles.isEmpty());
                assertEquals(expected.size(), triangles.size());
            }
        }
    }

    private static int sharedVertices(final int[] a, final int[] b) {
        var count = 0;
        for (final var va : a) {
            for (final var vb : b) {
                if (va == vb) {
                    count++;
                }
            }
        }
        return count;
    }

    private static List<Point3D> randomCloud(final long seed, final int n) {
        final var random = new Random(seed);
        final var result = new ArrayList<Point3D>(n);
        for (var i = 0; i < n; i++) {
            result.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(), random.nextDouble()));
        }
        return result;
    }

    /**
     * Deterministic quasi-uniform samples of the unit sphere (Fibonacci lattice).
     */
    private static List<Point3D> sphereSamples(final int n) {
        final var result = new ArrayList<Point3D>(n);
        final var golden = Math.PI * (3.0 - Math.sqrt(5.0));
        for (var i = 0; i < n; i++) {
            final var z = 1.0 - 2.0 * (i + 0.5) / n;
            final var r = Math.sqrt(1.0 - z * z);
            result.add(new InhomogeneousPoint3D(r * Math.cos(golden * i), r * Math.sin(golden * i), z));
        }
        return result;
    }

    /**
     * Deterministic jittered grid of samples of a torus.
     */
    private static List<Point3D> torusSamples() {
        final var random = new Random(7);
        final var result = new ArrayList<Point3D>();
        final var nu = 36;
        final var nv = 18;
        for (var i = 0; i < nu; i++) {
            for (var j = 0; j < nv; j++) {
                final var u = 2.0 * Math.PI * (i + 0.3 * random.nextDouble()) / nu;
                final var v = 2.0 * Math.PI * (j + 0.3 * random.nextDouble()) / nv;
                final var rho = TORUS_MAJOR_RADIUS + TORUS_MINOR_RADIUS * Math.cos(v);
                result.add(new InhomogeneousPoint3D(rho * Math.cos(u), rho * Math.sin(u),
                        TORUS_MINOR_RADIUS * Math.sin(v)));
            }
        }
        return result;
    }

    private static double torusDistance(final double[] p) {
        final var rho = Math.hypot(p[0], p[1]);
        return Math.hypot(rho - TORUS_MAJOR_RADIUS, p[2]) - TORUS_MINOR_RADIUS;
    }

    private static double[] centroid(final Triangle3D triangle) {
        final var a = triangle.getVertex1();
        final var b = triangle.getVertex2();
        final var c = triangle.getVertex3();
        return new double[]{(a.getInhomX() + b.getInhomX() + c.getInhomX()) / 3.0,
                (a.getInhomY() + b.getInhomY() + c.getInhomY()) / 3.0,
                (a.getInhomZ() + b.getInhomZ() + c.getInhomZ()) / 3.0};
    }

    private static double[] normal(final Triangle3D triangle) {
        final var a = triangle.getVertex1();
        final var b = triangle.getVertex2();
        final var c = triangle.getVertex3();
        final var ux = b.getInhomX() - a.getInhomX();
        final var uy = b.getInhomY() - a.getInhomY();
        final var uz = b.getInhomZ() - a.getInhomZ();
        final var vx = c.getInhomX() - a.getInhomX();
        final var vy = c.getInhomY() - a.getInhomY();
        final var vz = c.getInhomZ() - a.getInhomZ();
        return new double[]{uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx};
    }

    private static double dot(final double[] a, final double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double norm(final double[] a) {
        return Math.sqrt(dot(a, a));
    }

    private static Set<Integer> usedVertices(final List<int[]> indices) {
        final var result = new HashSet<Integer>();
        for (final var face : indices) {
            result.add(face[0]);
            result.add(face[1]);
            result.add(face[2]);
        }
        return result;
    }

    /**
     * Checks that each edge belongs to exactly two faces, traversed in opposite directions, and that the faces
     * around each vertex form a single fan (the link of the vertex is a single cycle).
     */
    private static void assertClosedManifold(final List<int[]> indices) {
        final var directed = new HashMap<List<Integer>, Integer>();
        final var links = new HashMap<Integer, HashMap<Integer, Integer>>();
        for (final var face : indices) {
            for (var i = 0; i < 3; i++) {
                directed.merge(List.of(face[i], face[(i + 1) % 3]), 1, Integer::sum);
                assertNull(links.computeIfAbsent(face[i], k -> new HashMap<>())
                        .put(face[(i + 1) % 3], face[(i + 2) % 3]));
            }
        }
        for (final var entry : directed.entrySet()) {
            assertEquals(1, entry.getValue());
            assertEquals(1, directed.getOrDefault(List.of(entry.getKey().get(1), entry.getKey().get(0)), 0));
        }
        for (final var link : links.values()) {
            final int start = link.keySet().iterator().next();
            int current = start;
            var count = 0;
            do {
                current = link.get(current);
                count++;
            } while (current != start && count <= link.size());
            assertEquals(link.size(), count);
        }
    }

    /**
     * Genus from the Euler characteristic V - E + F = 2 - 2g.
     */
    private static int genus(final List<int[]> indices) {
        final var vertices = usedVertices(indices).size();
        final var edges = indices.size() * 3 / 2;
        final var euler = vertices - edges + indices.size();
        assertEquals(0, euler % 2);
        return (2 - euler) / 2;
    }

    private static double signedVolume(final List<Triangle3D> triangles) {
        var volume = 0.0;
        for (final var triangle : triangles) {
            final var a = triangle.getVertex1();
            final var b = triangle.getVertex2();
            final var c = triangle.getVertex3();
            volume += (a.getInhomX() * (b.getInhomY() * c.getInhomZ() - b.getInhomZ() * c.getInhomY())
                    - a.getInhomY() * (b.getInhomX() * c.getInhomZ() - b.getInhomZ() * c.getInhomX())
                    + a.getInhomZ() * (b.getInhomX() * c.getInhomY() - b.getInhomY() * c.getInhomX())) / 6.0;
        }
        return volume;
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
