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

import com.irurueta.algebra.InPlaceLU;
import com.irurueta.algebra.RobustPredicates;
import com.irurueta.numerical.DoubleFactorialEstimator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DelaunayTriangulatorND}.
 */
class DelaunayTriangulatorNDTest {

    private static final long SEED = 987654321L;

    private static final DoubleFactorialEstimator FACTORIALS =
            new DoubleFactorialEstimator(DelaunayTriangulatorND.MAX_DIMENSIONS + 1);

    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, DelaunayTriangulatorND.MIN_DIMENSIONS);
        assertEquals(8, DelaunayTriangulatorND.MAX_DIMENSIONS);
        assertTrue(DelaunayTriangulatorND.RELATIVE_TOLERANCE > 0.0);
    }

    @Test
    void minPoints_whenDimensionsAreValid_returnsDimensionsPlusOne() {
        for (var d = DelaunayTriangulatorND.MIN_DIMENSIONS; d <= DelaunayTriangulatorND.MAX_DIMENSIONS; d++) {
            assertEquals(d + 1, DelaunayTriangulatorND.minPoints(d));
        }
    }

    @Test
    void minPoints_whenDimensionsAreOutOfRange_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DelaunayTriangulatorND.minPoints(1));
        assertThrows(IllegalArgumentException.class, () -> DelaunayTriangulatorND.minPoints(9));
    }

    @Test
    void triangulate_when2DRandomPointsWithDuplicates_matchesDelaunayTriangulator2D() throws Exception {
        final var random = new Random(SEED);
        for (var iter = 0; iter < 10; iter++) {
            final var points = new ArrayList<Point2D>();
            for (var i = 0; i < 30; i++) {
                points.add(new InhomogeneousPoint2D(random.nextDouble(), random.nextDouble()));
            }
            points.add(new InhomogeneousPoint2D(points.get(3).getInhomX(), points.get(3).getInhomY()));
            points.add(new InhomogeneousPoint2D(points.get(7).getInhomX(), points.get(7).getInhomY()));

            final var expected = new ArrayList<int[]>();
            new DelaunayTriangulator2D().triangulate(points, expected);
            final var indices = new ArrayList<int[]>();
            final var result = new DelaunayTriangulatorND<Point2D>().triangulate(points, indices);

            assertEquals(sortedSimplices(expected), sortedSimplices(result.simplices()));
            assertEquals(sortedSimplices(indices), sortedSimplices(result.simplices()));
            assertEquals(30, result.uniqueToOriginal().size());
        }
    }

    @Test
    void triangulate_when3DRandomPointsWithDuplicates_matchesDelaunayTetrahedralizer3D() throws Exception {
        final var random = new Random(SEED);
        for (var iter = 0; iter < 10; iter++) {
            final var points = new ArrayList<Point3D>();
            for (var i = 0; i < 25; i++) {
                points.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(),
                        random.nextDouble()));
            }
            points.add(new InhomogeneousPoint3D(points.get(2).getInhomX(), points.get(2).getInhomY(),
                    points.get(2).getInhomZ()));

            final var expected = new DelaunayTetrahedralizer3D().tetrahedralize(points);
            final var result = new DelaunayTriangulatorND<Point3D>().triangulate(points);

            assertEquals(sortedSimplices(expected.tetrahedra()), sortedSimplices(result.simplices()));
            assertEquals(25, result.uniqueToOriginal().size());
        }
    }

    @Test
    void triangulate_when4DRandomPoints_producesValidDelaunayTriangulation() throws Exception {
        checkRandom(4, 30, 3);
    }

    @Test
    void triangulate_when5DRandomPoints_producesValidDelaunayTriangulation() throws Exception {
        checkRandom(5, 20, 2);
    }

    @Test
    void triangulate_whenPointsAreCospherical_coversConvexHull() throws Exception {
        final var random = new Random(SEED);
        for (var d = 2; d <= 5; d++) {
            for (var iter = 0; iter < 3; iter++) {
                final var coordinates = new double[(d + 8) * d];
                for (var i = 0; i < d + 8; i++) {
                    var norm = 0.0;
                    for (var j = 0; j < d; j++) {
                        coordinates[i * d + j] = random.nextGaussian();
                        norm += coordinates[i * d + j] * coordinates[i * d + j];
                    }
                    norm = Math.sqrt(norm);
                    for (var j = 0; j < d; j++) {
                        coordinates[i * d + j] /= norm;
                    }
                }
                final var result = triangulate(coordinates, d);
                checkStructure(coordinates, d, result);
                checkVolume(coordinates, d, result);
            }
        }
    }

    @Test
    void triangulate_whenPointsAreHypercubeVertices_volumeEqualsOne() throws Exception {
        for (var d = 2; d <= 5; d++) {
            final var n = 1 << d;
            final var coordinates = new double[n * d];
            for (var i = 0; i < n; i++) {
                for (var j = 0; j < d; j++) {
                    coordinates[i * d + j] = (i >> j) & 1;
                }
            }
            final var result = triangulate(coordinates, d);

            checkStructure(coordinates, d, result);
            assertEquals(1.0, totalVolume(coordinates, d, result), 1e-9);
            checkEmptySpheres(coordinates, d, result);
        }
    }

    @Test
    void triangulate_whenPointsAreGrid_volumeEqualsGridVolume() throws Exception {
        final var d = 3;
        final var coordinates = new double[27 * d];
        for (var i = 0; i < 27; i++) {
            coordinates[i * d] = i % 3;
            coordinates[i * d + 1] = (i / 3) % 3;
            coordinates[i * d + 2] = i / 9;
        }
        final var result = triangulate(coordinates, d);

        checkStructure(coordinates, d, result);
        assertEquals(8.0, totalVolume(coordinates, d, result), 1e-9);
    }

    @Test
    void triangulate_when8DPointsAreProvided_isAccepted() throws Exception {
        final var random = new Random(SEED);
        final var d = 8;
        final var n = 12;
        final var coordinates = new double[n * d];
        for (var i = 0; i < coordinates.length; i++) {
            coordinates[i] = random.nextDouble();
        }
        final var result = triangulate(coordinates, d);

        assertTrue(!result.simplices().isEmpty());
        checkStructure(coordinates, d, result);
        checkVolume(coordinates, d, result);
    }

    @Test
    void triangulate_whenExactlyDimensionPlusOnePoints_returnsSingleSimplex() throws Exception {
        final var coordinates = new double[]{0.0, 0.0, 1.0, 0.0, 0.0, 1.0};
        final var result = triangulate(coordinates, 2);

        assertEquals(1, result.simplices().size());
        assertArrayEquals(new int[]{-1, -1, -1}, result.neighbours().get(0));
    }

    @Test
    void triangulate_whenPointsAreInHyperplane_throwsDegeneratePointsException() {
        final var random = new Random(SEED);
        final var coordinates = new double[10 * 4];
        for (var i = 0; i < 10; i++) {
            coordinates[i * 4] = random.nextDouble();
            coordinates[i * 4 + 1] = coordinates[i * 4];
            coordinates[i * 4 + 2] = random.nextDouble();
            coordinates[i * 4 + 3] = random.nextDouble();
        }

        assertThrows(DegeneratePointsException.class, () -> triangulate(coordinates, 4));
    }

    @Test
    void triangulate_whenPointsAreCoplanar3D_throwsDegeneratePointsException() {
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < 8; i++) {
            points.add(new InhomogeneousPoint3D(i, i * i, 0.0));
        }

        assertThrows(DegeneratePointsException.class, () -> new DelaunayTriangulatorND<Point3D>().triangulate(points));
    }

    @Test
    void triangulate_whenDistinctPointsAreFewerThanDimensionPlusOne_throwsDegeneratePointsException() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < 6; i++) {
            points.add(new InhomogeneousPoint2D(i % 2, 0.0));
        }

        assertThrows(DegeneratePointsException.class, () -> new DelaunayTriangulatorND<Point2D>().triangulate(points));
    }

    @Test
    void triangulate_whenFewerThanDimensionPlusOnePoints_throwsTriangulatorException() {
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < 3; i++) {
            points.add(new InhomogeneousPoint3D(i, i * i, 1.0));
        }

        assertThrows(TriangulatorException.class, () -> new DelaunayTriangulatorND<Point3D>().triangulate(points));
    }

    @Test
    void triangulate_whenCoordinatesAreNotFinite_throwsTriangulatorException() {
        final var withNan = pointsWith(Double.NaN);
        final var withInfinity = pointsWith(Double.POSITIVE_INFINITY);
        final var triangulator = new DelaunayTriangulatorND<PointND>();

        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(withNan));
        assertThrows(TriangulatorException.class, () -> triangulator.triangulate(withInfinity));
    }

    @Test
    void triangulate_whenPointsAreNullOrEmpty_throwsIllegalArgumentException() {
        final var triangulator = new DelaunayTriangulatorND<PointND>();
        final var empty = new ArrayList<PointND>();
        final var nullFirst = new ArrayList<PointND>();
        nullFirst.add(null);
        final var nullLater = new ArrayList<PointND>();
        nullLater.add(new InhomogeneousPointND(0.0, 0.0));
        nullLater.add(null);

        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(null));
        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(empty));
        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(nullFirst));
        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(nullLater));
    }

    @Test
    void triangulate_whenDimensionsAreMixed_throwsIllegalArgumentException() {
        final var points = new ArrayList<PointND>();
        points.add(new InhomogeneousPointND(0.0, 0.0));
        points.add(new InhomogeneousPointND(1.0, 0.0, 0.0));
        points.add(new InhomogeneousPointND(0.0, 1.0));
        points.add(new InhomogeneousPointND(1.0, 1.0));

        assertThrows(IllegalArgumentException.class, () -> new DelaunayTriangulatorND<PointND>().triangulate(points));
    }

    @Test
    void triangulate_whenDimensionsAreOutOfRange_throwsIllegalArgumentException() {
        final var triangulator = new DelaunayTriangulatorND<PointND>();
        final var oneDimension = new ArrayList<PointND>();
        final var nineDimensions = new ArrayList<PointND>();
        for (var i = 0; i < 12; i++) {
            oneDimension.add(new InhomogeneousPointND(new double[]{i}));
            final var coordinates = new double[9];
            coordinates[i % 9] = 1.0 + i;
            nineDimensions.add(new InhomogeneousPointND(coordinates));
        }

        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(oneDimension));
        assertThrows(IllegalArgumentException.class, () -> triangulator.triangulate(nineDimensions));
    }

    @Test
    void triangulate_whenCalledTwice_isDeterministic() throws Exception {
        final var random = new Random(SEED);
        final var coordinates = new double[25 * 4];
        for (var i = 0; i < coordinates.length; i++) {
            coordinates[i] = random.nextDouble();
        }

        final var first = triangulate(coordinates, 4);
        final var second = triangulate(coordinates, 4);

        assertEquals(first.simplices().size(), second.simplices().size());
        for (var s = 0; s < first.simplices().size(); s++) {
            assertArrayEquals(first.simplices().get(s), second.simplices().get(s));
            assertArrayEquals(first.neighbours().get(s), second.neighbours().get(s));
        }
    }

    @Test
    void triangulate_whenIndicesListIsProvided_clearsAndFillsIt() throws Exception {
        final var points = new ArrayList<Point2D>();
        points.add(new InhomogeneousPoint2D(0.0, 0.0));
        points.add(new InhomogeneousPoint2D(1.0, 0.0));
        points.add(new InhomogeneousPoint2D(0.0, 1.0));
        points.add(new InhomogeneousPoint2D(1.0, 1.0));
        final var indices = new ArrayList<int[]>();
        indices.add(new int[]{9, 9, 9});

        final var result = new DelaunayTriangulatorND<Point2D>().triangulate(points, indices);

        assertEquals(2, indices.size());
        assertEquals(result.simplices().size(), indices.size());
        assertNotNull(result.neighbours());
    }

    @Test
    void triangulation_whenCreated_copiesLists() {
        final var simplices = new ArrayList<int[]>();
        final var neighbours = new ArrayList<int[]>();
        final var unique = new ArrayList<Integer>();
        simplices.add(new int[]{0, 1, 2});
        neighbours.add(new int[]{-1, -1, -1});
        unique.add(0);

        final var result = new DelaunayTriangulatorND.Triangulation(simplices, neighbours, unique);
        simplices.clear();
        neighbours.clear();
        unique.clear();

        assertEquals(1, result.simplices().size());
        assertEquals(1, result.neighbours().size());
        assertEquals(1, result.uniqueToOriginal().size());
    }

    @Test
    void affineRank_whenPointsSpanSubspaces_returnsTheirDimension() throws Exception {
        // 4 points spanning 3D
        assertEquals(3, DelaunayTriangulatorND.affineRank(new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}, 4, 3,
                1e-12));
        // points on a plane of 3D
        assertEquals(2, DelaunayTriangulatorND.affineRank(new double[]{0, 0, 5, 1, 0, 5, 0, 1, 5, 1, 1, 5}, 4, 3,
                1e-12));
        // fewer points than dimensions (collinear pair in 4D)
        assertEquals(1, DelaunayTriangulatorND.affineRank(new double[]{0, 0, 0, 0, 1, 2, 3, 4}, 2, 4, 1e-12));
        // a single point and coincident points
        assertEquals(0, DelaunayTriangulatorND.affineRank(new double[]{1, 2}, 1, 2, 1e-12));
        assertEquals(0, DelaunayTriangulatorND.affineRank(new double[]{1, 2, 1, 2, 1, 2}, 3, 2, 1e-12));
        // a slightly perturbed plane is degenerate only within the threshold
        final var nearlyFlat = new double[]{0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1e-6};
        assertEquals(3, DelaunayTriangulatorND.affineRank(nearlyFlat, 4, 3, 1e-12));
        assertEquals(2, DelaunayTriangulatorND.affineRank(nearlyFlat, 4, 3, 1e-3));
    }

    private static List<PointND> pointsWith(final double bad) {
        final var points = new ArrayList<PointND>();
        points.add(new InhomogeneousPointND(0.0, 0.0));
        points.add(new InhomogeneousPointND(1.0, 0.0));
        points.add(new InhomogeneousPointND(0.0, 1.0));
        points.add(new InhomogeneousPointND(bad, 1.0));
        return points;
    }

    private static DelaunayTriangulatorND.Triangulation triangulate(final double[] coordinates, final int d)
            throws TriangulatorException {
        final var points = new ArrayList<PointND>();
        for (var i = 0; i < coordinates.length / d; i++) {
            points.add(new InhomogeneousPointND(Arrays.copyOfRange(coordinates, i * d, (i + 1) * d)));
        }
        return new DelaunayTriangulatorND<PointND>().triangulate(points);
    }

    private static Set<List<Integer>> sortedSimplices(final List<int[]> simplices) {
        final var result = new HashSet<List<Integer>>();
        for (final var simplex : simplices) {
            final var sorted = new ArrayList<Integer>();
            for (final var v : simplex) {
                sorted.add(v);
            }
            sorted.sort(null);
            result.add(sorted);
        }
        assertEquals(simplices.size(), result.size());
        return result;
    }

    private static void checkRandom(final int d, final int n, final int iterations) throws Exception {
        final var random = new Random(SEED + d);
        for (var iter = 0; iter < iterations; iter++) {
            final var coordinates = new double[n * d];
            for (var i = 0; i < coordinates.length; i++) {
                coordinates[i] = random.nextDouble();
            }
            final var result = triangulate(coordinates, d);

            checkStructure(coordinates, d, result);
            checkVolume(coordinates, d, result);
            checkEmptySpheres(coordinates, d, result);
            checkEuler(d, result);
        }
    }

    private static double[] vertices(final double[] coordinates, final int d, final int[] simplex) {
        final var result = new double[simplex.length * d];
        for (var i = 0; i < simplex.length; i++) {
            System.arraycopy(coordinates, simplex[i] * d, result, i * d, d);
        }
        return result;
    }

    private static double determinant(final double[] vertices, final int d, final double[] reference) {
        final var matrix = new double[d * d];
        for (var i = 0; i < d; i++) {
            for (var j = 0; j < d; j++) {
                final var base = reference != null ? reference[j] : vertices[d * d + j];
                matrix[i + j * d] = vertices[i * d + j] - base;
            }
        }
        return InPlaceLU.detInPlace(matrix, d);
    }

    private static double totalVolume(final double[] coordinates, final int d,
                                      final DelaunayTriangulatorND.Triangulation result) {
        var volume = 0.0;
        for (final var simplex : result.simplices()) {
            final var det = determinant(vertices(coordinates, d, simplex), d, null);
            assertTrue(det > 0.0);
            volume += det / FACTORIALS.factorial(d);
        }
        return volume;
    }

    /**
     * Volume of the convex hull computed as the sum of the cones from the centroid over the hull facets.
     */
    private static void checkVolume(final double[] coordinates, final int d,
                                    final DelaunayTriangulatorND.Triangulation result) {
        final var n = coordinates.length / d;
        final var centroid = new double[d];
        for (var i = 0; i < n; i++) {
            for (var j = 0; j < d; j++) {
                centroid[j] += coordinates[i * d + j] / n;
            }
        }
        var hullVolume = 0.0;
        for (var s = 0; s < result.simplices().size(); s++) {
            final var simplex = result.simplices().get(s);
            for (var f = 0; f <= d; f++) {
                if (result.neighbours().get(s)[f] >= 0) {
                    continue;
                }
                final var facet = new int[d];
                var k = 0;
                for (var i = 0; i <= d; i++) {
                    if (i != f) {
                        facet[k++] = simplex[i];
                    }
                }
                hullVolume += Math.abs(determinant(vertices(coordinates, d, facet), d, centroid))
                        / FACTORIALS.factorial(d);
            }
        }
        final var volume = totalVolume(coordinates, d, result);
        assertEquals(hullVolume, volume, 1e-9 * hullVolume);
    }

    private static void checkStructure(final double[] coordinates, final int d,
                                       final DelaunayTriangulatorND.Triangulation result) {
        final var simplices = result.simplices();
        assertEquals(simplices.size(), result.neighbours().size());
        for (var s = 0; s < simplices.size(); s++) {
            final var simplex = simplices.get(s);
            assertEquals(d + 1, simplex.length);
            assertTrue(determinant(vertices(coordinates, d, simplex), d, null) > 0.0);
            for (var f = 0; f <= d; f++) {
                final var neighbour = result.neighbours().get(s)[f];
                if (neighbour < 0) {
                    continue;
                }
                final var facet = facetOf(simplex, f);
                var found = false;
                for (var k = 0; k <= d; k++) {
                    if (result.neighbours().get(neighbour)[k] == s) {
                        assertArrayEquals(facet, facetOf(simplices.get(neighbour), k));
                        found = true;
                    }
                }
                assertTrue(found);
            }
        }
        // every facet is shared by at most two simplices
        final var counts = new java.util.HashMap<List<Integer>, Integer>();
        for (final var simplex : simplices) {
            for (var f = 0; f <= d; f++) {
                final var key = new ArrayList<Integer>();
                for (final var v : facetOf(simplex, f)) {
                    key.add(v);
                }
                counts.merge(key, 1, Integer::sum);
            }
        }
        assertTrue(counts.values().stream().allMatch(c -> c <= 2));
    }

    private static int[] facetOf(final int[] simplex, final int opposite) {
        final var facet = new int[simplex.length - 1];
        var k = 0;
        for (var i = 0; i < simplex.length; i++) {
            if (i != opposite) {
                facet[k++] = simplex[i];
            }
        }
        Arrays.sort(facet);
        return facet;
    }

    private static void checkEmptySpheres(final double[] coordinates, final int d,
                                          final DelaunayTriangulatorND.Triangulation result) {
        final var n = coordinates.length / d;
        for (final var simplex : result.simplices()) {
            final var vertices = vertices(coordinates, d, simplex);
            final var orientation = RobustPredicates.orientSign(vertices, d);
            assertEquals(1, orientation);
            final var members = new HashSet<Integer>();
            for (final var v : simplex) {
                members.add(v);
            }
            final var query = new double[d];
            for (var p = 0; p < n; p++) {
                if (members.contains(p)) {
                    continue;
                }
                System.arraycopy(coordinates, p * d, query, 0, d);
                assertTrue(orientation * RobustPredicates.inSphereSign(vertices, query, d) <= 0);
            }
        }
    }

    /**
     * Euler characteristic of a triangulated ball: the alternating sum of the number of faces of every dimension
     * is one.
     */
    private static void checkEuler(final int d, final DelaunayTriangulatorND.Triangulation result) {
        final var faces = new TreeSet<List<Integer>>((a, b) -> {
            if (a.size() != b.size()) {
                return Integer.compare(a.size(), b.size());
            }
            for (var i = 0; i < a.size(); i++) {
                final var c = Integer.compare(a.get(i), b.get(i));
                if (c != 0) {
                    return c;
                }
            }
            return 0;
        });
        for (final var simplex : result.simplices()) {
            final var sorted = simplex.clone();
            Arrays.sort(sorted);
            for (var mask = 1; mask < (1 << (d + 1)); mask++) {
                final var face = new ArrayList<Integer>();
                for (var i = 0; i <= d; i++) {
                    if ((mask & (1 << i)) != 0) {
                        face.add(sorted[i]);
                    }
                }
                faces.add(face);
            }
        }
        var euler = 0;
        for (final var face : faces) {
            euler += (face.size() % 2 == 1) ? 1 : -1;
        }
        assertEquals(1, euler);
    }
}
