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
import java.util.HashSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DelaunayTetrahedralizer3D}.
 */
class DelaunayTetrahedralizer3DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final int FACES = 4;

    private static final int RANDOM_POINTS = 60;

    private static final int RANDOM_RUNS = 5;

    /**
     * Checks the constants.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(4, DelaunayTetrahedralizer3D.MIN_POINTS);
        assertTrue(DelaunayTetrahedralizer3D.RELATIVE_TOLERANCE > 0.0);
    }

    /**
     * Four non coplanar points produce a single positively oriented tetrahedron without neighbours.
     */
    @Test
    void tetrahedralize_whenFourPoints_returnsSingleTetrahedron() throws GeometryException {
        final var points = List.<Point3D>of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0), point(0, 0, 1));

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

        assertEquals(1, result.tetrahedra().size());
        assertEquals(1, result.neighbours().size());
        assertEquals(4, result.uniqueToOriginal().size());
        assertEquals(1.0 / 6.0, volume(points, result), ABSOLUTE_ERROR);
        for (final var neighbour : result.neighbours().get(0)) {
            assertEquals(-1, neighbour);
        }
        assertTrue(orient(points, result.tetrahedra().get(0)) > 0.0);
    }

    /**
     * The corners of a cube are cospherical: the volume is still the one of the cube.
     */
    @Test
    void tetrahedralize_whenCubeCorners_coversCube() throws GeometryException {
        final var points = grid(2, 1.0);

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

        assertEquals(1.0, volume(points, result), ABSOLUTE_ERROR);
        assertValid(points, result);
    }

    /**
     * A cube with its centre is covered completely.
     */
    @Test
    void tetrahedralize_whenCubeAndCentre_coversCube() throws GeometryException {
        final var points = grid(2, 1.0);
        points.add(point(0.5, 0.5, 0.5));

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

        assertEquals(1.0, volume(points, result), ABSOLUTE_ERROR);
        assertValid(points, result);
    }

    /**
     * A regular grid (many cospherical points) is covered completely.
     */
    @Test
    void tetrahedralize_whenRegularGrid_coversGrid() throws GeometryException {
        final var points = grid(4, 3.0);

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

        assertEquals(27.0, volume(points, result), 1e-8);
        assertValid(points, result);
    }

    /**
     * Random points plus the corners of a cube: the hull is the cube.
     */
    @Test
    void tetrahedralize_whenRandomPointsInsideCube_coversCubeAndIsDelaunay() throws GeometryException {
        final var random = new Random(1234L);
        for (var run = 0; run < RANDOM_RUNS; run++) {
            final var points = grid(2, 1.0);
            for (var i = 0; i < RANDOM_POINTS; i++) {
                points.add(point(random.nextDouble(), random.nextDouble(), random.nextDouble()));
            }

            final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

            assertEquals(1.0, volume(points, result), ABSOLUTE_ERROR);
            assertValid(points, result);
        }
    }

    /**
     * Random points without a known hull: the boundary of the result is convex (no point lies outside any hull
     * face) and its enclosed volume equals the volume of the tetrahedra.
     */
    @Test
    void tetrahedralize_whenRandomPoints_boundaryIsConvexHull() throws GeometryException {
        final var random = new Random(4321L);
        for (var run = 0; run < RANDOM_RUNS; run++) {
            final var points = new ArrayList<Point3D>();
            for (var i = 0; i < RANDOM_POINTS; i++) {
                points.add(point(random.nextGaussian() * 3.0, random.nextGaussian(), random.nextGaussian() * 0.5));
            }

            final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

            assertValid(points, result);
            var boundaryVolume = 0.0;
            for (var t = 0; t < result.tetrahedra().size(); t++) {
                final var tetrahedron = result.tetrahedra().get(t);
                for (var f = 0; f < FACES; f++) {
                    if (result.neighbours().get(t)[f] >= 0) {
                        continue;
                    }
                    final var face = face(tetrahedron, f);
                    final var inside = tetrahedron[f];
                    final var sign = Math.signum(orient(points, new int[]{face[0], face[1], face[2], inside}));
                    for (var p = 0; p < points.size(); p++) {
                        final var o = orient(points, new int[]{face[0], face[1], face[2], p});
                        assertTrue(o * sign >= -1e-9, "point outside of hull face");
                    }
                    // signed volume of the cone from the origin to the face, outward oriented
                    final var o = orient(points, new int[]{face[0], face[1], face[2], inside});
                    final var cone = originOrient(points, face);
                    boundaryVolume += o > 0.0 ? cone : -cone;
                }
            }
            assertEquals(volume(points, result), boundaryVolume / 6.0, 1e-8);
        }
    }

    /**
     * Duplicated points are merged to their first occurrence.
     */
    @Test
    void tetrahedralize_whenDuplicatedPoints_mergesThemToFirstOccurrence() throws GeometryException {
        final var points = grid(2, 1.0);
        points.add(point(0, 0, 0));
        points.add(point(1, 1, 1));

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

        assertEquals(8, result.uniqueToOriginal().size());
        for (final var tetrahedron : result.tetrahedra()) {
            for (final var index : tetrahedron) {
                assertTrue(index < 8);
            }
        }
        assertEquals(1.0, volume(points, result), ABSOLUTE_ERROR);
    }

    /**
     * The optional list of indices is cleared and filled.
     */
    @Test
    void tetrahedralize_whenIndicesProvided_clearsAndFillsThem() throws GeometryException {
        final var points = grid(2, 1.0);
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9, 9});

        final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points, indices);

        assertEquals(result.tetrahedra().size(), indices.size());
        for (var i = 0; i < indices.size(); i++) {
            assertEquals(List.of(result.tetrahedra().get(i)[0], result.tetrahedra().get(i)[1]),
                    List.of(indices.get(i)[0], indices.get(i)[1]));
        }
    }

    /**
     * Results are deterministic.
     */
    @Test
    void tetrahedralize_whenCalledTwice_returnsSameResult() throws GeometryException {
        final var random = new Random(7L);
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < RANDOM_POINTS; i++) {
            points.add(point(random.nextDouble(), random.nextDouble(), random.nextDouble()));
        }
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        final var result1 = tetrahedralizer.tetrahedralize(points);
        final var result2 = tetrahedralizer.tetrahedralize(points);

        assertEquals(result1.tetrahedra().size(), result2.tetrahedra().size());
        for (var i = 0; i < result1.tetrahedra().size(); i++) {
            assertEquals(List.of(result1.tetrahedra().get(i)[0], result1.tetrahedra().get(i)[3]),
                    List.of(result2.tetrahedra().get(i)[0], result2.tetrahedra().get(i)[3]));
        }
    }

    /**
     * Coplanar points do not enclose a volume.
     */
    @Test
    void tetrahedralize_whenPointsAreCoplanar_throwsCoplanarPointsException() {
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                points.add(point(i, j, 0.0));
            }
        }
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        assertThrows(CoplanarPointsException.class, () -> tetrahedralizer.tetrahedralize(points));
    }

    /**
     * Colinear points are coplanar too.
     */
    @Test
    void tetrahedralize_whenPointsAreColinear_throwsCoplanarPointsException() {
        final var points = List.<Point3D>of(point(0, 0, 0), point(1, 1, 1), point(2, 2, 2), point(3, 3, 3));
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        assertThrows(CoplanarPointsException.class, () -> tetrahedralizer.tetrahedralize(points));
    }

    /**
     * Coincident points merge into fewer than four distinct points.
     */
    @Test
    void tetrahedralize_whenAllPointsCoincide_throwsCoplanarPointsException() {
        final var points = List.<Point3D>of(point(1, 1, 1), point(1, 1, 1), point(1, 1, 1), point(1, 1, 1));
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        assertThrows(CoplanarPointsException.class, () -> tetrahedralizer.tetrahedralize(points));
    }

    /**
     * Fewer than four points cannot be tetrahedralized.
     */
    @Test
    void tetrahedralize_whenLessThanFourPoints_throwsTriangulatorException() {
        final var points = List.<Point3D>of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0));
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        assertThrows(TriangulatorException.class, () -> tetrahedralizer.tetrahedralize(points));
    }

    /**
     * Non-finite coordinates are rejected.
     */
    @Test
    void tetrahedralize_whenNotFiniteCoordinates_throwsTriangulatorException() {
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();
        final var withNan = List.<Point3D>of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0),
                point(0, 0, Double.NaN));
        final var withInfinity = List.<Point3D>of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0),
                point(Double.POSITIVE_INFINITY, 0, 1));

        assertThrows(TriangulatorException.class, () -> tetrahedralizer.tetrahedralize(withNan));
        assertThrows(TriangulatorException.class, () -> tetrahedralizer.tetrahedralize(withInfinity));
    }

    /**
     * Points at infinity are rejected.
     */
    @Test
    void tetrahedralize_whenPointAtInfinity_throwsTriangulatorException() {
        final var points = List.<Point3D>of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0),
                new HomogeneousPoint3D(0.0, 0.0, 1.0, 0.0));
        final var tetrahedralizer = new DelaunayTetrahedralizer3D();

        assertThrows(TriangulatorException.class, () -> tetrahedralizer.tetrahedralize(points));
    }

    /**
     * Nearly coplanar points are tetrahedralized, never into an empty result, and the tetrahedra fill the hull.
     */
    @Test
    void tetrahedralize_whenNearlyCoplanarPoints_returnsTetrahedraCoveringHull() throws GeometryException {
        for (var exponent = 3; exponent <= 12; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var points = List.of(point(0, 0, 0), point(1, 0, h), point(1, 1, 0), point(0, 1, h),
                    point(0.5, 0.4, h / 2.0));

            final var result = new DelaunayTetrahedralizer3D().tetrahedralize(points);

            assertFalse(result.tetrahedra().isEmpty(), "empty for h = " + h);
            for (final var tetrahedron : result.tetrahedra()) {
                assertTrue(orient(points, tetrahedron) > 0.0);
            }
            // the hull is the tetrahedron of the four outer points, whose volume is h / 3
            final var expected = h / 3.0;
            assertEquals(expected, volume(points, result), 1e-6 * expected, "volume for h = " + h);
        }
    }

    /**
     * The result record defensively copies its lists.
     */
    @Test
    void tetrahedralization_whenListsAreModifiedAfterwards_keepsOriginalContent() {
        final var tetrahedra = new ArrayList<int[]>();
        tetrahedra.add(new int[]{0, 1, 2, 3});
        final var neighbours = new ArrayList<int[]>();
        neighbours.add(new int[]{-1, -1, -1, -1});
        final var unique = new ArrayList<Integer>(List.of(0, 1, 2, 3));

        final var result = new DelaunayTetrahedralizer3D.Tetrahedralization(tetrahedra, neighbours, unique);
        tetrahedra.clear();
        neighbours.clear();
        unique.clear();

        assertEquals(1, result.tetrahedra().size());
        assertEquals(1, result.neighbours().size());
        assertEquals(4, result.uniqueToOriginal().size());
        assertNotSame(tetrahedra, result.tetrahedra());
        assertNotEquals(0, result.uniqueToOriginal().size());
    }

    private static void assertValid(final List<Point3D> points, final DelaunayTetrahedralizer3D.Tetrahedralization
            result) {
        final var tetrahedra = result.tetrahedra();
        final var neighbours = result.neighbours();
        assertEquals(tetrahedra.size(), neighbours.size());

        // positive orientation, empty circumsphere
        for (final var tetrahedron : tetrahedra) {
            assertTrue(orient(points, tetrahedron) > 0.0, "tetrahedron not positively oriented");
            for (var p = 0; p < points.size(); p++) {
                if (p == tetrahedron[0] || p == tetrahedron[1] || p == tetrahedron[2] || p == tetrahedron[3]) {
                    continue;
                }
                assertTrue(inSphere(points, tetrahedron, p) <= ABSOLUTE_ERROR, "circumsphere not empty");
            }
        }

        // neighbours are mutual and share the face
        for (var t = 0; t < tetrahedra.size(); t++) {
            for (var f = 0; f < FACES; f++) {
                final var other = neighbours.get(t)[f];
                if (other < 0) {
                    continue;
                }
                var found = false;
                for (var g = 0; g < FACES; g++) {
                    if (neighbours.get(other)[g] == t) {
                        found = true;
                        assertEquals(sortedFace(tetrahedra.get(t), f), sortedFace(tetrahedra.get(other), g));
                    }
                }
                assertTrue(found, "neighbour is not mutual");
            }
        }

        // Euler characteristic of a ball: V - E + F - T = 1
        final var vertices = new HashSet<Integer>();
        final var edges = new HashSet<List<Integer>>();
        final var faces = new HashSet<List<Integer>>();
        for (final var tetrahedron : tetrahedra) {
            for (var i = 0; i < FACES; i++) {
                vertices.add(tetrahedron[i]);
                faces.add(sortedFace(tetrahedron, i));
                for (var j = i + 1; j < FACES; j++) {
                    edges.add(List.of(Math.min(tetrahedron[i], tetrahedron[j]),
                            Math.max(tetrahedron[i], tetrahedron[j])));
                }
            }
        }
        assertEquals(1, vertices.size() - edges.size() + faces.size() - tetrahedra.size());
    }

    private static List<Integer> sortedFace(final int[] tetrahedron, final int face) {
        final var vertices = new ArrayList<Integer>();
        for (var i = 0; i < FACES; i++) {
            if (i != face) {
                vertices.add(tetrahedron[i]);
            }
        }
        vertices.sort(null);
        return vertices;
    }

    private static int[] face(final int[] tetrahedron, final int face) {
        final var result = new int[3];
        var k = 0;
        for (var i = 0; i < FACES; i++) {
            if (i != face) {
                result[k++] = tetrahedron[i];
            }
        }
        return result;
    }

    private static double volume(final List<Point3D> points,
                                 final DelaunayTetrahedralizer3D.Tetrahedralization result) {
        var sum = 0.0;
        for (final var tetrahedron : result.tetrahedra()) {
            sum += orient(points, tetrahedron) / 6.0;
        }
        return sum;
    }

    private static double orient(final List<Point3D> points, final int[] t) {
        final var a = points.get(t[0]);
        final var b = points.get(t[1]);
        final var c = points.get(t[2]);
        final var d = points.get(t[3]);
        return DelaunayEngine3D.orient3D(a.getInhomX(), a.getInhomY(), a.getInhomZ(),
                b.getInhomX(), b.getInhomY(), b.getInhomZ(), c.getInhomX(), c.getInhomY(), c.getInhomZ(),
                d.getInhomX(), d.getInhomY(), d.getInhomZ());
    }

    private static double originOrient(final List<Point3D> points, final int[] face) {
        final var a = points.get(face[0]);
        final var b = points.get(face[1]);
        final var c = points.get(face[2]);
        return DelaunayEngine3D.orient3D(a.getInhomX(), a.getInhomY(), a.getInhomZ(),
                b.getInhomX(), b.getInhomY(), b.getInhomZ(), c.getInhomX(), c.getInhomY(), c.getInhomZ(),
                0.0, 0.0, 0.0);
    }

    private static double inSphere(final List<Point3D> points, final int[] t, final int p) {
        final var a = points.get(t[0]);
        final var b = points.get(t[1]);
        final var c = points.get(t[2]);
        final var d = points.get(t[3]);
        final var e = points.get(p);
        return DelaunayEngine3D.inSphere(a.getInhomX(), a.getInhomY(), a.getInhomZ(),
                b.getInhomX(), b.getInhomY(), b.getInhomZ(), c.getInhomX(), c.getInhomY(), c.getInhomZ(),
                d.getInhomX(), d.getInhomY(), d.getInhomZ(), e.getInhomX(), e.getInhomY(), e.getInhomZ());
    }

    private static List<Point3D> grid(final int count, final double size) {
        final var points = new ArrayList<Point3D>();
        final var step = size / (count - 1);
        for (var i = 0; i < count; i++) {
            for (var j = 0; j < count; j++) {
                for (var k = 0; k < count; k++) {
                    points.add(point(i * step, j * step, k * step));
                }
            }
        }
        return points;
    }

    private static Point3D point(final double x, final double y, final double z) {
        return new InhomogeneousPoint3D(x, y, z);
    }
}
