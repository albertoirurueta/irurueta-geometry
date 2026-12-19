/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
import java.util.HashSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class KDTree2DTest {

    private static final double ABSOLUTE_ERROR = 1e-9;
    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final int MIN_POINTS = 50;
    private static final int MAX_POINTS = 500;

    /**
     * Number of dimensions of a 2D tree.
     */
    private static final int DIMENSIONS = 2;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() {
        // test empty list
        final var points = new ArrayList<Point2D>();

        // check
        assertThrows(IllegalArgumentException.class, () -> new KDTree2D(points));

        // one point list
        points.add(Point2D.create());

        // check
        assertThrows(IllegalArgumentException.class, () -> new KDTree2D(points));

        // two point list
        points.add(Point2D.create());

        // check
        assertThrows(IllegalArgumentException.class, () -> new KDTree2D(points));

        // three point list
        points.add(Point2D.create());
        var tree = new KDTree2D(points);

        assertNotNull(tree);

        // random list of points
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points2 = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points2.add(new InhomogeneousPoint2D(x, y));
        }

        tree = new KDTree2D(points2);

        assertNotNull(tree);

        assertEquals(3, KDTree2D.MIN_PTS);
    }

    @Test
    void distance_whenTwoIndices_returnsDistanceOrBigWhenEqual() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            for (var j = 0; j < n; j++) {

                if (i == j) {
                    // for equal indices distance is BIG
                    assertEquals(KDTree.BIG, tree.distance(i, j), 0.0);
                } else {
                    final var pj = points.get(j);
                    assertEquals(tree.distance(i, j), pi.distanceTo(pj), ABSOLUTE_ERROR);
                }
            }
        }
    }

    @Test
    void locateBoxIndex_whenPointGiven_returnsIndexOfContainingBox() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        for (var i = 0; i < n; i++) {
            final var p = points.get(i);
            final var boxIndex = tree.locateBoxIndex(p);

            final var box = tree.boxes[boxIndex];

            // point is inside box, so its distance is zero
            assertEquals(0.0, box.getDistance(p), 0.0);
        }
    }

    @Test
    void locateBox_whenPointGiven_returnsContainingBox() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        for (var i = 0; i < n; i++) {
            final var p = points.get(i);
            final var box = tree.locateBox(p);

            // point is inside box, so its distance is zero
            assertEquals(0.0, box.getDistance(p), 0.0);
        }
    }

    @Test
    void nearestIndex_whenPointInCollection_returnsPointIndex() {
        // test with a point inside the collection
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        var bestIndex = 0;
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                    bestIndex = j;
                }
            }

            final var nearestIndex = tree.nearestIndex(pi);

            assertSame(points.get(nearestIndex), bestP);
            assertEquals(nearestIndex, bestIndex);
        }
    }

    @Test
    void nearestIndex_whenPointNotInCollection_returnsNearestIndex() {
        // test with a point not contained in the collection
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var p = new InhomogeneousPoint2D(x, y);

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        var bestIndex = 0;
        // find nearest
        var bestDist = Double.MAX_VALUE;
        for (var j = 0; j < n; j++) {
            final var pj = points.get(j);
            final var dist = p.distanceTo(pj);
            if (dist < bestDist) {
                bestDist = dist;
                bestP = pj;
                bestIndex = j;
            }
        }

        final var nearestIndex = tree.nearestIndex(p);

        assertSame(bestP, points.get(nearestIndex));
        assertEquals(nearestIndex, bestIndex);
    }

    @Test
    void nearestPoint_whenPointInCollection_returnsSamePoint() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                }
            }

            final var nearestPoint = tree.nearestPoint(pi);

            assertSame(bestP, nearestPoint);
        }
    }

    @Test
    void nearestPoint_whenPointNotInCollection_returnsNearestPoint() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var p = new InhomogeneousPoint2D(x, y);

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        // find nearest
        var bestDist = Double.MAX_VALUE;
        for (var j = 0; j < n; j++) {
            final var pj = points.get(j);
            final var dist = p.distanceTo(pj);
            if (dist < bestDist) {
                bestDist = dist;
                bestP = pj;
            }
        }

        final var nearestPoint = tree.nearestPoint(p);

        assertSame(bestP, nearestPoint);
    }

    @Test
    void nNearest_whenIndexAndNeighborIndicesWithOneNearest_returnsNearestIndex() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        var bestIndex = 0;
        final var nn = new int[1];
        final var dn = new double[1];
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                if (i == j) {
                    continue;
                }

                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                    bestIndex = j;
                }
            }

            tree.nNearest(i, nn, dn, 1);

            assertEquals(nn[0], bestIndex);
            assertSame(bestP, points.get(nn[0]));
        }

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, nn, dn, -1));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, nn, dn, n));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, nn, dn, n - 1));
    }

    @Test
    void nNearest_whenIndexAndNeighborIndicesWithSeveralNearest_returnsNearestIndices() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS + 1, MAX_POINTS);

        final var numberNearest = randomizer.nextInt(MIN_POINTS, numberPoints);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        final var bestDistances = new double[numberNearest];
        final var bestIndices = new int[numberNearest];
        final var nn = new int[numberNearest];
        final var dn = new double[numberNearest];
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            for (var k = 0; k < numberNearest; k++) {
                // find nearest
                bestDistances[k] = Double.MAX_VALUE;
                for (var j = 0; j < numberPoints; j++) {
                    if (i == j) {
                        continue;
                    }

                    final var pj = points.get(j);
                    final var dist = pi.distanceTo(pj);
                    if (dist < bestDistances[k]) {
                        bestDistances[k] = dist;
                        bestIndices[k] = j;
                    }
                }
            }

            tree.nNearest(i, nn, dn, numberNearest);

            // check that result contains all nearest points
            for (var k = 0; k < numberNearest; k++) {
                var found = false;
                for (var m = 0; m < numberNearest; m++) {
                    if (bestIndices[k] == nn[m]) {
                        found = true;
                        break;
                    }
                }

                assertTrue(found);
            }
        }
    }

    @Test
    void nNearest_whenPointAndNeighborIndicesWithOneNearest_returnsNearestIndex() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        var bestIndex = 0;
        final var nn = new int[1];
        final var dn = new double[1];
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                if (i == j) {
                    continue;
                }

                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                    bestIndex = j;
                }
            }

            tree.nNearest(pi, nn, dn, 1);

            assertEquals(nn[0], bestIndex);
            assertSame(bestP, points.get(nn[0]));
        }

        // Force IllegalArgumentException
        final var p0 = points.get(0);
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, nn, dn, -1));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, nn, dn, n));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, nn, dn, n - 1));
    }

    @Test
    void nNearest_whenPointAndNeighborIndicesWithSeveralNearest_returnsNearestIndices() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS + 1, MAX_POINTS);

        final var numberNearest = randomizer.nextInt(MIN_POINTS, numberPoints);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        final var bestDistances = new double[numberNearest];
        final var bestIndices = new int[numberNearest];
        final var nn = new int[numberNearest];
        final var dn = new double[numberNearest];
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            for (var k = 0; k < numberNearest; k++) {
                // find nearest
                bestDistances[k] = Double.MAX_VALUE;
                for (var j = 0; j < numberPoints; j++) {
                    if (i == j) {
                        continue;
                    }

                    final var pj = points.get(j);
                    final var dist = pi.distanceTo(pj);
                    if (dist < bestDistances[k]) {
                        bestDistances[k] = dist;
                        bestIndices[k] = j;
                    }
                }
            }

            tree.nNearest(pi, nn, dn, numberNearest);

            // check that result contains all nearest points
            for (var k = 0; k < numberNearest; k++) {
                var found = false;
                for (var m = 0; m < numberNearest; m++) {
                    if (bestIndices[k] == nn[m]) {
                        found = true;
                        break;
                    }
                }

                assertTrue(found);
            }
        }
    }

    @Test
    void nNearest_whenIndexAndNeighborPointsWithOneNearest_returnsNearestPoint() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        final var pn = new Point2D[1];
        final var dn = new double[1];
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                if (i == j) {
                    continue;
                }

                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                }
            }

            tree.nNearest(i, pn, dn, 1);

            assertSame(bestP, pn[0]);
        }

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, pn, dn, -1));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, pn, dn, n));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(0, pn, dn, n - 1));
    }

    @Test
    void nNearest_whenIndexAndNeighborPointsWithSeveralNearest_returnsNearestPoints() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS + 1, MAX_POINTS);

        final var numberNearest = randomizer.nextInt(MIN_POINTS, numberPoints);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        final var bestDistances = new double[numberNearest];
        final var bestPoints = new Point2D[numberNearest];
        final var pn = new Point2D[numberNearest];
        final var dn = new double[numberNearest];
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            for (var k = 0; k < numberNearest; k++) {
                // find nearest
                bestDistances[k] = Double.MAX_VALUE;
                for (var j = 0; j < numberPoints; j++) {
                    if (i == j) {
                        continue;
                    }

                    final var pj = points.get(j);
                    final var dist = pi.distanceTo(pj);
                    if (dist < bestDistances[k]) {
                        bestDistances[k] = dist;
                        bestPoints[k] = pj;
                    }
                }
            }

            tree.nNearest(i, pn, dn, numberNearest);

            // check that result contains all nearest points
            for (var k = 0; k < numberNearest; k++) {
                var found = false;
                for (var m = 0; m < numberNearest; m++) {
                    if (bestPoints[k] == pn[m]) {
                        found = true;
                        break;
                    }
                }

                assertTrue(found);
            }
        }
    }

    @Test
    void nNearest_whenPointAndNeighborPointsWithOneNearest_returnsNearestPoint() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        Point2D bestP = null;
        final var pn = new Point2D[1];
        final var dn = new double[1];
        for (var i = 0; i < n; i++) {
            final var pi = points.get(i);

            // find nearest
            var bestDist = Double.MAX_VALUE;
            for (var j = 0; j < n; j++) {
                if (i == j) {
                    continue;
                }

                final var pj = points.get(j);
                final var dist = pi.distanceTo(pj);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestP = pj;
                }
            }

            tree.nNearest(pi, pn, dn, 1);

            assertSame(bestP, pn[0]);
        }

        // Force IllegalArgumentException
        final var p0 = points.get(0);
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, pn, dn, -1));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, pn, dn, n));
        assertThrows(IllegalArgumentException.class, () -> tree.nNearest(p0, pn, dn, n - 1));
    }

    @Test
    void nNearest_whenPointAndNeighborPointsWithSeveralNearest_returnsNearestPoints() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS + 1, MAX_POINTS);

        final var numberNearest = randomizer.nextInt(MIN_POINTS, numberPoints);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }

        final var tree = new KDTree2D(points);

        final var bestDistances = new double[numberNearest];
        final var bestPoints = new Point2D[numberNearest];
        final var pn = new Point2D[numberNearest];
        final var dn = new double[numberNearest];
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            for (var k = 0; k < numberNearest; k++) {
                // find nearest
                bestDistances[k] = Double.MAX_VALUE;
                for (var j = 0; j < numberPoints; j++) {
                    if (i == j) {
                        continue;
                    }

                    final var pj = points.get(j);
                    final var dist = pi.distanceTo(pj);
                    if (dist < bestDistances[k]) {
                        bestDistances[k] = dist;
                        bestPoints[k] = pj;
                    }
                }
            }

            tree.nNearest(pi, pn, dn, numberNearest);

            // check that result contains all nearest points
            for (var k = 0; k < numberNearest; k++) {
                var found = false;
                for (var m = 0; m < numberNearest; m++) {
                    if (bestPoints[k] == pn[m]) {
                        found = true;
                        break;
                    }
                }

                assertTrue(found);
            }
        }
    }

    @Test
    void locateNear_whenNeighborIndicesRequested_returnsIndicesWithinRadius() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        var minX = Double.MAX_VALUE;
        var minY = Double.MAX_VALUE;
        var maxX = -Double.MAX_VALUE;
        var maxY = -Double.MAX_VALUE;
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));

            if (x < minX) {
                minX = x;
            }
            if (y < minY) {
                minY = y;
            }
            if (x > maxX) {
                maxX = x;
            }
            if (y > maxY) {
                maxY = y;
            }
        }

        final var lo = new InhomogeneousPoint2D(minX, minY);
        final var hi = new InhomogeneousPoint2D(maxX, maxY);
        final var maxDist = lo.distanceTo(hi);

        final var r = maxDist * randomizer.nextDouble(0.25, 0.5);

        final var tree = new KDTree2D(points);

        final var expected = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            expected.clear();

            for (var j = 0; j < numberPoints; j++) {
                final var pj = points.get(j);

                if (pi.distanceTo(pj) <= r) {
                    expected.add(pj);
                }
            }

            final var numExpected = expected.size();
            final var list = new int[numExpected];
            final var result = tree.locateNear(pi, r, list, numExpected);

            // check
            assertEquals(result, numExpected);

            for (var j = 0; j < numExpected; j++) {
                final var pj = points.get(list[j]);

                assertTrue(expected.contains(pj));
                assertTrue(pj.distanceTo(pi) <= r);
            }
        }

        // Force IllegalArgumentException
        final var list = new int[numberPoints];
        final var p0 = points.get(0);
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(p0, -1.0, list, numberPoints));
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(p0, 1.0, list, 0));

        final var list2 = new int[numberPoints - 1];
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(p0, 1.0, list2, numberPoints));
    }

    @Test
    void locateNear_whenNeighborPointsRequested_returnsPointsWithinRadius() {
        final var randomizer = new UniformRandomizer();
        final var numberPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        var minX = Double.MAX_VALUE;
        var minY = Double.MAX_VALUE;
        var maxX = -Double.MAX_VALUE;
        var maxY = -Double.MAX_VALUE;
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));

            if (x < minX) {
                minX = x;
            }
            if (y < minY) {
                minY = y;
            }
            if (x > maxX) {
                maxX = x;
            }
            if (y > maxY) {
                maxY = y;
            }
        }

        final var lo = new InhomogeneousPoint2D(minX, minY);
        final var hi = new InhomogeneousPoint2D(maxX, maxY);
        final var maxDist = lo.distanceTo(hi);

        final var r = maxDist * randomizer.nextDouble(0.25, 0.5);

        final var tree = new KDTree2D(points);

        final var expected = new ArrayList<Point2D>();
        for (var i = 0; i < numberPoints; i++) {
            final var pi = points.get(i);

            expected.clear();

            for (var j = 0; j < numberPoints; j++) {
                final var pj = points.get(j);

                if (pi.distanceTo(pj) <= r) {
                    expected.add(pj);
                }
            }

            final var numExpected = expected.size();
            final var plist = new Point2D[numExpected];
            final var result = tree.locateNear(pi, r, plist, numExpected);

            // check
            assertEquals(result, numExpected);

            for (var j = 0; j < numExpected; j++) {
                final var pj = plist[j];

                assertTrue(expected.contains(pj));
                assertTrue(pj.distanceTo(pi) <= r);
            }
        }

        // Force IllegalArgumentException
        final var plist = new Point2D[numberPoints];
        final var p0 = points.get(0);
        assertThrows(IllegalArgumentException.class,
                () -> tree.locateNear(p0, -1.0, plist, numberPoints));
        assertThrows(IllegalArgumentException.class, () -> tree.locateNear(p0, 1.0, plist, 0));

        final var plist2 = new Point2D[numberPoints - 1];
        assertThrows(IllegalArgumentException.class,
                () -> tree.locateNear(p0, 1.0, plist2, numberPoints));
    }

    @Test
    void boxNode_whenCreated_exposesBoundsAndValidatesArguments() {

        final var lo = Point2D.create();
        final var hi = Point2D.create();
        final var mom = 1;
        final var d1 = 2;
        final var d2 = 3;
        final var ptLo = 4;
        final var ptHi = 5;

        KDTree.BoxNode<Point2D> node = new KDTree.BoxNode<>(lo, hi, mom, d1, d2, ptLo, ptHi);

        // check
        assertSame(lo, node.getLo());
        assertSame(hi, node.getHi());
        assertEquals(mom, node.getMom());
        assertEquals(d1, node.getDau1());
        assertEquals(d2, node.getDau2());
        assertEquals(ptLo, node.getPtLo());
        assertEquals(ptHi, node.getPtHi());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> node.setLo(hi));
        assertThrows(IllegalArgumentException.class, () -> node.setHi(lo));
        assertThrows(IllegalArgumentException.class, () -> node.setBounds(hi, lo));
    }

    /**
     * Checks that the query point validation hook inherited by {@link KDTree2D} is a no-op, so that any 2D query
     * point (finite or not) is accepted and queries keep working as before.
     */
    @Test
    void validateQueryPoint_whenTwoDimensionalTree_doesNothing() {
        final var tree = createRandomTree();
        final var randomizer = new UniformRandomizer();
        final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var point = new InhomogeneousPoint2D(x, y);
        final var nonFinitePoint = new InhomogeneousPoint2D(Double.NaN, Double.POSITIVE_INFINITY);

        assertDoesNotThrow(() -> tree.validateQueryPoint(point));
        assertDoesNotThrow(() -> tree.validateQueryPoint(nonFinitePoint));
        assertDoesNotThrow(() -> tree.locateBoxIndex(point));
        assertDoesNotThrow(() -> tree.nearestIndex(point));
    }

    /**
     * Checks that a {@link KDTree2D} stores two dimensions when it is built.
     */
    @Test
    void getStoredDimensions_whenTwoDimensionalTree_returnsTwo() {
        final var tree = createRandomTree();

        assertEquals(DIMENSIONS, tree.getStoredDimensions());
        assertEquals(tree.getDimensions(), tree.getStoredDimensions());
    }

    /**
     * Checks that a zero radius finds every stored point equal to the query, including duplicates lying on the
     * splitting planes of the tree.
     */
    @Test
    void locateNear_whenZeroRadiusAndPointsOnSplittingPlanes_findsAllEqualPoints() {
        final var points = new ArrayList<Point2D>();
        for (var copy = 0; copy < 2; copy++) {
            for (var x = 0; x < 5; x++) {
                for (var y = 0; y < 5; y++) {
                    points.add(new InhomogeneousPoint2D(x, y));
                }
            }
        }
        final var n = points.size();
        final var tree = new KDTree2D(points);

        final var list = new int[n];
        for (final var query : points) {
            final var count = tree.locateNear(query, 0.0, list, n);

            final var expected = new HashSet<Integer>();
            for (var i = 0; i < n; i++) {
                if (points.get(i).distanceTo(query) == 0.0) {
                    expected.add(i);
                }
            }
            final var found = new HashSet<Integer>();
            for (var i = 0; i < count; i++) {
                found.add(list[i]);
            }
            assertEquals(expected, found);
        }
    }

    /**
     * Checks that a box node copy keeps its five indices and has independent corners, through {@code copy()}, the
     * copy constructor, {@code copyFrom} and {@code copyTo}, also through a reference of the base type.
     */
    @Test
    void boxNodeCopy_whenCopied_keepsIndicesAndCopiesCorners() {
        final var node = new KDTree.BoxNode<Point2D>(new InhomogeneousPoint2D(1.0, 2.0),
                new InhomogeneousPoint2D(3.0, 4.0), 1, 2, 3, 4, 5);

        final var copy = node.copy();
        final var constructed = new KDTree.BoxNode<>(node);
        final Box<Point2D> base = node;
        final var viaBase = base.copy();

        for (final Box<Point2D> result : List.of(copy, constructed, viaBase)) {
            assertNotSame(node, result);
            assertSame(KDTree.BoxNode.class, result.getClass());
            assertEquals(node.getLo(), result.getLo());
            assertEquals(node.getHi(), result.getHi());
            assertNotSame(node.getLo(), result.getLo());
            assertNotSame(node.getHi(), result.getHi());
            final var resultNode = (KDTree.BoxNode<Point2D>) result;
            assertEquals(1, resultNode.getMom());
            assertEquals(2, resultNode.getDau1());
            assertEquals(3, resultNode.getDau2());
            assertEquals(4, resultNode.getPtLo());
            assertEquals(5, resultNode.getPtHi());
        }

        // independence
        copy.getLo().setInhomogeneousCoordinate(0, 100.0);
        assertEquals(1.0, node.getLo().getInhomogeneousCoordinate(0), 0.0);

        // copyFrom and copyTo replace corners and indices without modifying previous corners
        final var previousLo = new InhomogeneousPoint2D(-1.0, -2.0);
        final var previousHi = new InhomogeneousPoint2D(-3.0, -4.0);
        final var destination = new KDTree.BoxNode<Point2D>(previousLo, previousHi, 6, 7, 8, 9, 10);
        destination.copyFrom(node);

        assertEquals(node.getLo(), destination.getLo());
        assertNotSame(node.getLo(), destination.getLo());
        assertEquals(1, destination.getMom());
        assertEquals(2, destination.getDau1());
        assertEquals(3, destination.getDau2());
        assertEquals(4, destination.getPtLo());
        assertEquals(5, destination.getPtHi());
        assertEquals(new InhomogeneousPoint2D(-1.0, -2.0), previousLo);
        assertEquals(new InhomogeneousPoint2D(-3.0, -4.0), previousHi);

        final var other = new KDTree.BoxNode<Point2D>(previousLo, previousHi, 6, 7, 8, 9, 10);
        node.copyTo(other);
        assertEquals(5, other.getPtHi());
        assertEquals(node.getHi(), other.getHi());

        // self copy
        node.copyFrom(node);
        assertEquals(1, node.getMom());
        assertEquals(new InhomogeneousPoint2D(1.0, 2.0), node.getLo());
    }

    /**
     * Checks that copying a box node validates its arguments and leaves the destination unmodified on failure.
     */
    @Test
    void boxNodeCopy_whenInvalidArguments_throwsExceptionsAndKeepsDestination() {
        final var node = new KDTree.BoxNode<Point2D>(new InhomogeneousPoint2D(1.0, 2.0),
                new InhomogeneousPoint2D(3.0, 4.0), 1, 2, 3, 4, 5);
        final Box<Point2D> plainBox = new Box2D();

        assertThrows(NullPointerException.class, () -> node.copyFrom(null));
        assertThrows(NullPointerException.class, () -> node.copyTo(null));
        assertThrows(NullPointerException.class, () -> new KDTree.BoxNode<>((KDTree.BoxNode<Point2D>) null));
        assertThrows(IllegalArgumentException.class, () -> node.copyFrom(plainBox));
        assertThrows(IllegalArgumentException.class, () -> plainBox.copyFrom(node));
        assertThrows(IllegalArgumentException.class, () -> node.copyTo(plainBox));

        assertEquals(new InhomogeneousPoint2D(1.0, 2.0), node.getLo());
        assertEquals(5, node.getPtHi());
    }

    /**
     * Creates a tree containing a random number of random 2D points.
     *
     * @return created tree.
     */
    private static KDTree2D createRandomTree() {
        final var randomizer = new UniformRandomizer();
        final var n = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            points.add(new InhomogeneousPoint2D(x, y));
        }
        return new KDTree2D(points);
    }
}
