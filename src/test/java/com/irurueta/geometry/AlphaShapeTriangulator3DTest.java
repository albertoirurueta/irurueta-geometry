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

import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link AlphaShapeTriangulator3D}.
 */
class AlphaShapeTriangulator3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    @Test
    void constructor_whenCreated_hasAutomaticAlphaAndExpectedMethod() {
        final var triangulator = new AlphaShapeTriangulator3D();

        assertTrue(triangulator.isAutomaticAlpha());
        assertTrue(Double.isNaN(triangulator.getAlpha()));
        assertEquals(TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR, triangulator.getMethod());
    }

    @Test
    void setAlpha_whenValid_getAlphaReturnsValue() {
        final var triangulator = new AlphaShapeTriangulator3D();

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
        final var triangulator = new AlphaShapeTriangulator3D();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(0.0));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(-1.0));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setAlpha(Double.NaN));
    }

    @Test
    void triangulate_whenAlphaIsInfinity_equalsConvexHull() throws TriangulatorException {
        final var vertices = randomCloud(3, 60);
        final var triangulator = new AlphaShapeTriangulator3D();
        triangulator.setAlpha(Double.POSITIVE_INFINITY);

        final var indices = new ArrayList<int[]>();
        final var expectedIndices = new ArrayList<int[]>();
        final var triangles = triangulator.triangulate(vertices, indices);
        final var expected = new ConvexHullTriangulator3D().triangulate(vertices, expectedIndices);

        assertEquals(expected.size(), triangles.size());
        assertEquals(faceSet(expectedIndices), faceSet(indices));
        assertEquals(signedVolume(expected), signedVolume(triangles), ABSOLUTE_ERROR);
    }

    @Test
    void triangulate_whenAlphaBelowMinimumCircumradius_throwsTriangulatorException() {
        final var vertices = randomCloud(4, 30);
        final var triangulator = new AlphaShapeTriangulator3D();
        triangulator.setAlpha(1e-6);

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenCShapedCloudAndSmallAlpha_recoversConcavity() throws TriangulatorException {
        final var vertices = cCloud();
        final var hull = new ConvexHullTriangulator3D().triangulate(vertices);
        final var triangulator = new AlphaShapeTriangulator3D();
        triangulator.setAlpha(1.2);

        final var indices = new ArrayList<int[]>();
        final var triangles = triangulator.triangulate(vertices, indices);

        final var hullVolume = signedVolume(hull);
        final var volume = signedVolume(triangles);
        assertTrue(volume > 0.0);
        assertTrue(volume < 0.85 * hullVolume);
        assertTrue(triangles.size() > hull.size());
        assertClosedSurface(indices);
    }

    @Test
    void triangulate_whenAlphaKeepsSolidPart_surfaceIsClosedAndOutward() throws TriangulatorException {
        final var vertices = randomCloud(7, 120);
        final var triangulator = new AlphaShapeTriangulator3D();
        triangulator.setAlpha(1.0);

        final var indices = new ArrayList<int[]>();
        final var triangles = triangulator.triangulate(vertices, indices);

        assertEquals(triangles.size(), indices.size());
        assertEdgesBalanced(indices);
        assertTrue(signedVolume(triangles) > 0.0);
        for (var i = 0; i < triangles.size(); i++) {
            assertTrue(triangles.get(i).getVertex1() == vertices.get(indices.get(i)[0]));
            assertTrue(triangles.get(i).getVertex2() == vertices.get(indices.get(i)[1]));
            assertTrue(triangles.get(i).getVertex3() == vertices.get(indices.get(i)[2]));
        }
    }

    @Test
    void triangulate_whenAlphaUnset_isDeterministicAndEqualsExplicitAutomaticAlpha() throws TriangulatorException {
        final var vertices = cCloud();
        final var automatic = new AlphaShapeTriangulator3D();

        final var indices1 = new ArrayList<int[]>();
        final var indices2 = new ArrayList<int[]>();
        automatic.triangulate(vertices, indices1);
        automatic.triangulate(vertices, indices2);

        final var explicit = new AlphaShapeTriangulator3D();
        explicit.setAlpha(AutomaticAlpha.forPoints3D(vertices));
        final var indices3 = new ArrayList<int[]>();
        explicit.triangulate(vertices, indices3);

        assertEquals(faceSet(indices1), faceSet(indices2));
        assertEquals(faceSet(indices1), faceSet(indices3));
        assertClosedSurface(indices1);
    }

    @Test
    void triangulate_whenIndicesProvidedWithPreviousContent_clearsThem() throws TriangulatorException {
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9});
        final var triangulator = new AlphaShapeTriangulator3D();
        triangulator.setAlpha(Double.POSITIVE_INFINITY);

        final var triangles = triangulator.triangulate(randomCloud(5, 20), indices);

        assertEquals(triangles.size(), indices.size());
        for (final var face : indices) {
            assertTrue(face[0] != 9 || face[1] != 9 || face[2] != 9);
        }
    }

    @Test
    void triangulate_whenCoplanarPoints_fallsBackToDelaunay() throws TriangulatorException {
        final var random = new Random(5);
        final var vertices = new ArrayList<Point3D>();
        for (var i = 0; i < 20; i++) {
            vertices.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(), 0.0));
        }

        final var indices = new ArrayList<int[]>();
        final var expectedIndices = new ArrayList<int[]>();
        final var triangles = new AlphaShapeTriangulator3D().triangulate(vertices, indices);
        final var expected = new DelaunayTriangulator3D().triangulate(vertices, expectedIndices);

        assertEquals(expected.size(), triangles.size());
        assertEquals(faceSet(expectedIndices), faceSet(indices));
    }

    @Test
    void triangulate_whenThreePoints_fallsBackToDelaunay() throws TriangulatorException {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, 0),
                new InhomogeneousPoint3D(0, 1, 0));
        final var indices = new ArrayList<int[]>();

        final var triangles = new AlphaShapeTriangulator3D().triangulate(vertices, indices);

        assertEquals(1, triangles.size());
        assertEquals(1, indices.size());
    }

    @Test
    void triangulate_whenLessThanThreePoints_throwsTriangulatorException() {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(1, 0, 0));
        final var triangulator = new AlphaShapeTriangulator3D();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(vertices));
    }

    @Test
    void triangulate_whenPolygon_delegatesToConstrainedDelaunay() throws Exception {
        final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0), new InhomogeneousPoint3D(2, 0, 0),
                new InhomogeneousPoint3D(2, 1, 0), new InhomogeneousPoint3D(1, 1, 0),
                new InhomogeneousPoint3D(1, 2, 0), new InhomogeneousPoint3D(0, 2, 0));
        final var polygon = new Polygon3D(vertices);

        final var triangles = new AlphaShapeTriangulator3D().triangulate(polygon);
        final var expected = new ConstrainedDelaunayTriangulator3D().triangulate(polygon);

        assertEquals(expected.size(), triangles.size());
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
        assertPolygonIndices(new AlphaShapeTriangulator3D(), convexTiltedPolygon(), false);
    }

    /**
     * Checks that a concave polygon in a tilted plane is triangulated reporting consistent indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndIndicesAndConcavePolygon_returnsConsistentIndices() throws Exception {
        assertPolygonIndices(new AlphaShapeTriangulator3D(), concaveTiltedPolygon(), false);
    }

    /**
     * Checks that a pre-filled indices list is cleared before storing indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndPrefilledIndices_clearsListFirst() throws Exception {
        assertPolygonIndices(new AlphaShapeTriangulator3D(), concaveTiltedPolygon(), true);
    }

    /**
     * Checks that a null indices list is accepted and the triangles match the overload without indices.
     *
     * @throws Exception if triangulation fails.
     */
    @Test
    void triangulate_whenPolygonAndNullIndices_returnsTriangles() throws Exception {
        final var triangulator = new AlphaShapeTriangulator3D();
        final var polygon = new Polygon3D(concaveTiltedPolygon());
        final var triangles = triangulator.triangulate(polygon, null);
        assertEquals(triangulator.triangulate(polygon).size(), triangles.size());
        assertTrue(!triangles.isEmpty());
    }

    /**
     * With the nearly coplanar points of the issue, an infinite alpha returns the faces of the convex hull and the
     * automatic alpha throws, down to 1e-12. At 1e-13 both return the flat fallback.
     */
    @Test
    void triangulate_whenNearlyCoplanarPointsOfIssue_returnsHullOrThrowsOrFallsBackToFlat()
            throws TriangulatorException {
        for (var exponent = 1; exponent <= 13; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var vertices = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0),
                    new InhomogeneousPoint3D(1, 0, h), new InhomogeneousPoint3D(1, 1, 0),
                    new InhomogeneousPoint3D(0, 1, h), new InhomogeneousPoint3D(0.5, 0.4, h / 2.0));
            final var infinite = new AlphaShapeTriangulator3D();
            infinite.setAlpha(Double.POSITIVE_INFINITY);
            final var automatic = new AlphaShapeTriangulator3D();

            final var infiniteIndices = new ArrayList<int[]>();
            final var triangles = infinite.triangulate(vertices, infiniteIndices);

            assertFalse(triangles.isEmpty(), "empty for h = " + h);
            final var expectedIndices = new ArrayList<int[]>();
            final var expected = exponent <= 12
                    ? new ConvexHullTriangulator3D().triangulate(vertices, expectedIndices)
                    : new DelaunayTriangulator3D().triangulate(vertices, expectedIndices);
            assertEquals(expected.size(), triangles.size(), "triangles for h = " + h);
            assertEquals(faceSet(expectedIndices), faceSet(infiniteIndices));
            if (exponent <= 12) {
                assertEquals(4, triangles.size());
                assertClosedSurface(infiniteIndices);
                assertEdgesBalanced(infiniteIndices);
                assertTrue(signedVolume(triangles) > 0.0);
                assertThrows(TriangulatorException.class, () -> automatic.triangulate(vertices),
                        "automatic alpha for h = " + h);
            } else {
                final var automaticIndices = new ArrayList<int[]>();
                final var automaticTriangles = automatic.triangulate(vertices, automaticIndices);
                assertEquals(expected.size(), automaticTriangles.size());
                assertEquals(faceSet(expectedIndices), faceSet(automaticIndices));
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

    /**
     * Jittered grid forming a C-shaped slab: 6x6x2 points minus a 4x2 notch open towards +x.
     */
    private static List<Point3D> cCloud() {
        final var random = new Random(13);
        final var result = new ArrayList<Point3D>();
        for (var x = 0; x < 6; x++) {
            for (var y = 0; y < 6; y++) {
                if (x >= 2 && (y == 2 || y == 3)) {
                    continue;
                }
                for (var z = 0; z < 2; z++) {
                    result.add(new InhomogeneousPoint3D(x + 0.05 * random.nextDouble(),
                            y + 0.05 * random.nextDouble(), z + 0.05 * random.nextDouble()));
                }
            }
        }
        return result;
    }

    private static Set<List<Integer>> faceSet(final List<int[]> indices) {
        final var result = new HashSet<List<Integer>>();
        for (final var face : indices) {
            final var sorted = new int[]{face[0], face[1], face[2]};
            Arrays.sort(sorted);
            result.add(List.of(sorted[0], sorted[1], sorted[2]));
        }
        return result;
    }

    private static void assertClosedSurface(final List<int[]> indices) {
        final var counts = new HashMap<List<Integer>, Integer>();
        for (final var face : indices) {
            for (var i = 0; i < 3; i++) {
                counts.merge(List.of(face[i], face[(i + 1) % 3]), 1, Integer::sum);
            }
        }
        for (final var entry : counts.entrySet()) {
            assertEquals(1, entry.getValue());
            assertEquals(1, counts.getOrDefault(List.of(entry.getKey().get(1), entry.getKey().get(0)), 0));
        }
    }

    /**
     * Checks that each directed edge is matched by its reverse, which holds for closed oriented surfaces even if
     * they touch themselves along an edge (non-manifold).
     */
    private static void assertEdgesBalanced(final List<int[]> indices) {
        final var counts = new HashMap<List<Integer>, Integer>();
        for (final var face : indices) {
            for (var i = 0; i < 3; i++) {
                counts.merge(List.of(face[i], face[(i + 1) % 3]), 1, Integer::sum);
            }
        }
        for (final var entry : counts.entrySet()) {
            assertEquals(entry.getValue(),
                    counts.getOrDefault(List.of(entry.getKey().get(1), entry.getKey().get(0)), 0));
        }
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
