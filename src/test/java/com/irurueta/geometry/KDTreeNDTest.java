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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link KDTreeND}.
 */
class KDTreeNDTest {

    /**
     * Absolute error used to compare distances.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Minimum value of random coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum value of random coordinates.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum number of random points.
     */
    private static final int MIN_POINTS = 50;

    /**
     * Maximum number of random points.
     */
    private static final int MAX_POINTS = 500;

    /**
     * Number of random queries executed on each test.
     */
    private static final int TIMES = 20;

    /**
     * Number of nearest neighbours requested on nNearest tests.
     */
    private static final int N_NEAREST = 5;

    /**
     * Minimum radius used on locateNear tests.
     */
    private static final double MIN_RADIUS = 10.0;

    /**
     * Maximum radius used on locateNear tests.
     */
    private static final double MAX_RADIUS = 60.0;

    /**
     * Number of duplicated points used on duplicates test.
     */
    private static final int DUPLICATES = 4;

    /**
     * Checks that a tree built from valid points has the number of dimensions of the points.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 2, 3, 5, 8})
    void getDimensions_whenPointsHaveDimensions_returnsPointDimensions(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var points = createRandomPoints(randomizer, dims, KDTree.MIN_PTS);

        final var tree = new KDTreeND(points);

        assertEquals(dims, tree.getDimensions());
    }

    /**
     * Checks that a null collection is rejected.
     */
    @Test
    void constructor_whenCollectionIsNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(null));
    }

    /**
     * Checks that an empty collection is rejected.
     */
    @Test
    void constructor_whenCollectionIsEmpty_throwsIllegalArgumentException() {
        final var points = new ArrayList<PointND>();

        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(points));
    }

    /**
     * Checks that a collection containing a null point is rejected.
     */
    @Test
    void constructor_whenCollectionContainsNullPoint_throwsIllegalArgumentException() {
        final var points = new ArrayList<PointND>();
        points.add(new InhomogeneousPointND(1.0, 2.0));
        points.add(null);
        points.add(new InhomogeneousPointND(3.0, 4.0));

        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(points));
    }

    /**
     * Checks that a collection containing points of different dimensions is rejected.
     */
    @Test
    void constructor_whenPointsHaveMixedDimensions_throwsIllegalArgumentException() {
        final var points = new ArrayList<PointND>();
        points.add(new InhomogeneousPointND(1.0, 2.0));
        points.add(new InhomogeneousPointND(3.0, 4.0));
        points.add(new InhomogeneousPointND(5.0, 6.0, 7.0));

        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(points));
    }

    /**
     * Checks that collections having fewer than {@link KDTree#MIN_PTS} points are rejected.
     */
    @Test
    void constructor_whenFewerThanMinPoints_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var onePoint = createRandomPoints(randomizer, 4, 1);
        final var twoPoints = createRandomPoints(randomizer, 4, KDTree.MIN_PTS - 1);

        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(onePoint));
        assertThrows(IllegalArgumentException.class, () -> new KDTreeND(twoPoints));
    }

    /**
     * Checks that query points with a number of dimensions different from the tree are rejected by every
     * point-taking query.
     */
    @Test
    void queries_whenQueryPointHasWrongDimensions_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var points = createRandomPoints(randomizer, 4, MIN_POINTS);
        final var tree = new KDTreeND(points);
        final PointND wrong = new InhomogeneousPointND(3);
        final var nn = new int[N_NEAREST];
        final var dn = new double[N_NEAREST];
        final var pn = new PointND[N_NEAREST];
        final var list = new int[MIN_POINTS];
        final var plist = new PointND[MIN_POINTS];

        assertThrows(IllegalArgumentException.class, () -> tree.locateBoxIndex(wrong));
        assertThrows(IllegalArgumentException.class, () -> tree.locateBox(wrong));
        assertThrows(IllegalArgumentException.class, () -> tree.nearestIndex(wrong));
        assertThrows(IllegalArgumentException.class, () -> tree.nearestPoint(wrong));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(wrong, nn, dn, N_NEAREST));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(wrong, pn, dn, N_NEAREST));
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(wrong, MIN_RADIUS, list, MIN_POINTS));
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(wrong, MIN_RADIUS, plist, MIN_POINTS));
    }

    /**
     * Checks that every point-taking query rejects a null query point.
     */
    @Test
    void queries_whenQueryPointIsNull_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var points = createRandomPoints(randomizer, 4, MIN_POINTS);
        final var tree = new KDTreeND(points);
        final var nn = new int[N_NEAREST];
        final var dn = new double[N_NEAREST];
        final var list = new int[MIN_POINTS];

        assertThrows(IllegalArgumentException.class, () -> tree.locateBoxIndex(null));
        assertThrows(IllegalArgumentException.class, () -> tree.nearestIndex(null));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest((PointND) null, nn, dn, N_NEAREST));
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(null, MIN_RADIUS, list, MIN_POINTS));
    }

    /**
     * Checks that a tree can be built from a collection of a {@link PointND} subtype.
     */
    @Test
    void constructor_whenCollectionOfSubtype_buildsTree() {
        final var randomizer = new UniformRandomizer();
        final var points = new ArrayList<InhomogeneousPointND>();
        for (final var point : createRandomPoints(randomizer, 4, MIN_POINTS)) {
            points.add(new InhomogeneousPointND(point));
        }

        final var tree = new KDTreeND(points);

        assertEquals(4, tree.getDimensions());
        final var query = points.get(points.size() / 2);
        assertEquals(points.size() / 2, tree.nearestIndex(query));
    }

    /**
     * Checks that a zero radius finds every stored point equal to the query in a 1D tree with many repeated
     * coordinates lying on splitting planes.
     */
    @Test
    void locateNear_whenZeroRadiusAndRepeatedCoordinates_findsAllEqualPoints() {
        final var points = new ArrayList<PointND>();
        for (var copy = 0; copy < 3; copy++) {
            for (var v = 0; v < 7; v++) {
                points.add(new InhomogeneousPointND((double) v));
            }
        }
        final var n = points.size();
        final var tree = new KDTreeND(points);

        final var list = new int[n];
        for (final var query : points) {
            final var count = tree.locateNear(query, 0.0, list, n);
            final var expected = IntStream.range(0, n).filter(i -> points.get(i).distanceTo(query) == 0.0)
                    .boxed().collect(Collectors.toSet());
            assertEquals(expected, toSet(list, count));
        }
    }

    /**
     * Checks that a 2D tree gives the same results as {@link KDTree2D} for the same random points.
     */
    @Test
    void queries_when2DPoints_matchKDTree2D() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var pointsND = createRandomPoints(randomizer, 2, n);
        final var points2D = new ArrayList<Point2D>();
        for (final var p : pointsND) {
            points2D.add(new InhomogeneousPoint2D(p.getInhomogeneousCoordinate(0), p.getInhomogeneousCoordinate(1)));
        }

        final var treeND = new KDTreeND(pointsND);
        final var tree2D = new KDTree2D(points2D);

        for (var t = 0; t < TIMES; t++) {
            final var queryND = createRandomPoint(randomizer, 2);
            final Point2D query2D = new InhomogeneousPoint2D(queryND.getInhomogeneousCoordinate(0),
                    queryND.getInhomogeneousCoordinate(1));

            assertEquals(tree2D.nearestIndex(query2D), treeND.nearestIndex(queryND));

            final var nnND = new int[N_NEAREST];
            final var nn2D = new int[N_NEAREST];
            treeND.nNearest(queryND, nnND, new double[N_NEAREST], N_NEAREST);
            tree2D.nNearest(query2D, nn2D, new double[N_NEAREST], N_NEAREST);
            assertEquals(toSet(nn2D, N_NEAREST), toSet(nnND, N_NEAREST));

            final var r = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
            final var listND = new int[n];
            final var list2D = new int[n];
            final var countND = treeND.locateNear(queryND, r, listND, n);
            final var count2D = tree2D.locateNear(query2D, r, list2D, n);
            assertEquals(toSet(list2D, count2D), toSet(listND, countND));
        }
    }

    /**
     * Checks that a 3D tree gives the same results as {@link KDTree3D} for the same random points.
     */
    @Test
    void queries_when3DPoints_matchKDTree3D() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var pointsND = createRandomPoints(randomizer, 3, n);
        final var points3D = new ArrayList<Point3D>();
        for (final var p : pointsND) {
            points3D.add(new InhomogeneousPoint3D(p.getInhomogeneousCoordinate(0), p.getInhomogeneousCoordinate(1),
                    p.getInhomogeneousCoordinate(2)));
        }

        final var treeND = new KDTreeND(pointsND);
        final var tree3D = new KDTree3D(points3D);

        for (var t = 0; t < TIMES; t++) {
            final var queryND = createRandomPoint(randomizer, 3);
            final Point3D query3D = new InhomogeneousPoint3D(queryND.getInhomogeneousCoordinate(0),
                    queryND.getInhomogeneousCoordinate(1), queryND.getInhomogeneousCoordinate(2));

            assertEquals(tree3D.nearestIndex(query3D), treeND.nearestIndex(queryND));

            final var nnND = new int[N_NEAREST];
            final var nn3D = new int[N_NEAREST];
            treeND.nNearest(queryND, nnND, new double[N_NEAREST], N_NEAREST);
            tree3D.nNearest(query3D, nn3D, new double[N_NEAREST], N_NEAREST);
            assertEquals(toSet(nn3D, N_NEAREST), toSet(nnND, N_NEAREST));

            final var r = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS);
            final var listND = new int[n];
            final var list3D = new int[n];
            final var countND = treeND.locateNear(queryND, r, listND, n);
            final var count3D = tree3D.locateNear(query3D, r, list3D, n);
            assertEquals(toSet(list3D, count3D), toSet(listND, countND));
        }
    }

    /**
     * Checks that nearestIndex and nearestPoint match a brute force search in higher dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {4, 5, 6, 7, 8})
    void nearestIndex_whenHighDimensionalPoints_matchesBruteForce(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, dims, n);
        final var tree = new KDTreeND(points);

        for (var t = 0; t < TIMES; t++) {
            final var query = createRandomPoint(randomizer, dims);
            final var expected = bruteForceNearestIndex(points, query);

            assertEquals(expected, tree.nearestIndex(query));
            assertSame(points.get(expected), tree.nearestPoint(query));
        }
    }

    /**
     * Checks that nNearest by index matches a brute force search in higher dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {4, 5, 6, 7, 8})
    void nNearest_whenIndexAndHighDimensionalPoints_matchesBruteForce(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, dims, n);
        final var tree = new KDTreeND(points);

        for (var t = 0; t < TIMES; t++) {
            final var jpt = randomizer.nextInt(0, n);
            final var nn = new int[N_NEAREST];
            final var dn = new double[N_NEAREST];
            tree.nNearest(jpt, nn, dn, N_NEAREST);

            final var expected = bruteForceNNearest(points, jpt, N_NEAREST);
            assertEquals(toSet(expected, N_NEAREST), toSet(nn, N_NEAREST));
            for (var i = 0; i < N_NEAREST; i++) {
                assertEquals(points.get(jpt).distanceTo(points.get(nn[i])), dn[i], ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks that nNearest by point (returning indices and points) matches a brute force search in higher
     * dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {4, 5, 6, 7, 8})
    void nNearest_whenPointAndHighDimensionalPoints_matchesBruteForce(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, dims, n);
        final var tree = new KDTreeND(points);

        for (var t = 0; t < TIMES; t++) {
            final var query = createRandomPoint(randomizer, dims);
            final var nearest = bruteForceNearestIndex(points, query);
            final var expected = toSet(bruteForceNNearest(points, nearest, N_NEAREST), N_NEAREST);

            final var nn = new int[N_NEAREST];
            tree.nNearest(query, nn, new double[N_NEAREST], N_NEAREST);
            assertEquals(expected, toSet(nn, N_NEAREST));

            final var pn = new PointND[N_NEAREST];
            tree.nNearest(query, pn, new double[N_NEAREST], N_NEAREST);
            final var expectedPoints = expected.stream().map(points::get).collect(Collectors.toSet());
            assertEquals(expectedPoints, new HashSet<>(Arrays.asList(pn)));
        }
    }

    /**
     * Checks that locateNear matches a brute force search in higher dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {4, 5, 6, 7, 8})
    void locateNear_whenHighDimensionalPoints_matchesBruteForce(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, dims, n);
        final var tree = new KDTreeND(points);

        for (var t = 0; t < TIMES; t++) {
            final var query = createRandomPoint(randomizer, dims);
            final var r = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS) * 2.0;
            final var expected = IntStream.range(0, n).filter(i -> points.get(i).distanceTo(query) <= r)
                    .boxed().collect(Collectors.toSet());

            final var list = new int[n];
            final var count = tree.locateNear(query, r, list, n);
            assertEquals(expected, toSet(list, count));

            final var plist = new PointND[n];
            final var pcount = tree.locateNear(query, r, plist, n);
            final var expectedPoints = expected.stream().map(points::get).collect(Collectors.toSet());
            assertEquals(expectedPoints, new HashSet<>(Arrays.asList(plist).subList(0, pcount)));
        }
    }

    /**
     * Checks that the box located for a query point contains such point in higher dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {4, 5, 6, 7, 8})
    void locateBox_whenHighDimensionalPoints_returnsBoxContainingQuery(final int dims) {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, dims, n);
        final var tree = new KDTreeND(points);

        for (var t = 0; t < TIMES; t++) {
            final var query = createRandomPoint(randomizer, dims);
            final var box = tree.locateBox(query);

            assertSame(box, tree.locateBox(query));
            assertEquals(0.0, box.getDistance(query), 0.0);
            for (var i = 0; i < dims; i++) {
                final var coord = query.getInhomogeneousCoordinate(i);
                assertTrue(box.getLo().getInhomogeneousCoordinate(i) <= coord);
                assertTrue(coord <= box.getHi().getInhomogeneousCoordinate(i));
            }
        }
    }

    /**
     * Checks that a 1D tree works and matches a brute force search.
     */
    @Test
    void queries_when1DPoints_matchBruteForce() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var points = createRandomPoints(randomizer, 1, n);
        final var tree = new KDTreeND(points);

        assertEquals(1, tree.getDimensions());
        for (var t = 0; t < TIMES; t++) {
            final var query = createRandomPoint(randomizer, 1);
            final var nearest = bruteForceNearestIndex(points, query);
            assertEquals(nearest, tree.nearestIndex(query));

            final var nn = new int[N_NEAREST];
            tree.nNearest(query, nn, new double[N_NEAREST], N_NEAREST);
            assertEquals(toSet(bruteForceNNearest(points, nearest, N_NEAREST), N_NEAREST), toSet(nn, N_NEAREST));

            final var r = randomizer.nextDouble(MIN_RADIUS, MAX_RADIUS) / 10.0;
            final var expected = IntStream.range(0, n).filter(i -> points.get(i).distanceTo(query) <= r)
                    .boxed().collect(Collectors.toSet());
            final var list = new int[n];
            final var count = tree.locateNear(query, r, list, n);
            assertEquals(expected, toSet(list, count));
        }
    }

    /**
     * Checks that duplicated points are stored and found by the tree.
     */
    @Test
    void queries_whenDuplicatedPoints_findAllDuplicates() {
        final var randomizer = new UniformRandomizer();
        final var dims = 4;
        final var points = createRandomPoints(randomizer, dims, MIN_POINTS);
        final var duplicated = createRandomPoint(randomizer, dims);
        final var duplicateIndices = new HashSet<Integer>();
        for (var i = 0; i < DUPLICATES; i++) {
            duplicateIndices.add(points.size());
            points.add(new InhomogeneousPointND(duplicated));
        }
        final var n = points.size();

        final var tree = new KDTreeND(points);

        final var nearest = tree.nearestIndex(duplicated);
        assertTrue(duplicateIndices.contains(nearest));
        assertEquals(0.0, tree.nearestPoint(duplicated).distanceTo(duplicated), 0.0);

        final var nn = new int[DUPLICATES - 1];
        final var dn = new double[DUPLICATES - 1];
        tree.nNearest(nearest, nn, dn, DUPLICATES - 1);
        final var expectedOthers = new HashSet<>(duplicateIndices);
        expectedOthers.remove(nearest);
        assertEquals(expectedOthers, toSet(nn, DUPLICATES - 1));
        for (final var d : dn) {
            assertEquals(0.0, d, 0.0);
        }

        final var list = new int[n];
        final var count = tree.locateNear(duplicated, 0.0, list, n);
        assertEquals(duplicateIndices, toSet(list, count));
    }

    /**
     * Creates a list of random points.
     *
     * @param randomizer randomizer.
     * @param dims       number of dimensions.
     * @param n          number of points.
     * @return list of random points.
     */
    private static List<PointND> createRandomPoints(final UniformRandomizer randomizer, final int dims,
                                                    final int n) {
        final var points = new ArrayList<PointND>();
        for (var i = 0; i < n; i++) {
            points.add(createRandomPoint(randomizer, dims));
        }
        return points;
    }

    /**
     * Creates a random point.
     *
     * @param randomizer randomizer.
     * @param dims       number of dimensions.
     * @return random point.
     */
    private static PointND createRandomPoint(final UniformRandomizer randomizer, final int dims) {
        final var coords = new double[dims];
        randomizer.fill(coords, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        return new InhomogeneousPointND(coords);
    }

    /**
     * Finds the index of the closest point by brute force.
     *
     * @param points points.
     * @param query  query point.
     * @return index of closest point.
     */
    private static int bruteForceNearestIndex(final List<PointND> points, final PointND query) {
        return IntStream.range(0, points.size()).boxed()
                .min(Comparator.comparingDouble(i -> points.get(i).distanceTo(query))).orElseThrow();
    }

    /**
     * Finds by brute force the indices of the n closest points to the point at provided index, excluding it.
     *
     * @param points points.
     * @param jpt    index of reference point.
     * @param n      number of neighbours.
     * @return indices of the n closest points.
     */
    private static int[] bruteForceNNearest(final List<PointND> points, final int jpt, final int n) {
        final var ref = points.get(jpt);
        return IntStream.range(0, points.size()).filter(i -> i != jpt).boxed()
                .sorted(Comparator.comparingDouble(i -> points.get(i).distanceTo(ref)))
                .limit(n).mapToInt(Integer::intValue).toArray();
    }

    /**
     * Converts the first elements of an array of indices into a set.
     *
     * @param values array of indices.
     * @param count  number of elements to take.
     * @return set of indices.
     */
    private static Set<Integer> toSet(final int[] values, final int count) {
        return Arrays.stream(values, 0, count).boxed().collect(Collectors.toSet());
    }
}
