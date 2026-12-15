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
import java.util.List;
import java.util.Random;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiDiagramND}.
 */
class VoronoiDiagramNDTest {

    private static final long SEED = 123456789L;

    private static final double TOLERANCE = 1e-6;

    @Test
    void constructor_when2DRandomSites_matchesVoronoiDiagram2D() throws Exception {
        final var random = new Random(SEED);
        for (var iter = 0; iter < 5; iter++) {
            final var sites = new ArrayList<Point2D>();
            for (var i = 0; i < 40; i++) {
                sites.add(new InhomogeneousPoint2D(random.nextDouble(), random.nextDouble()));
            }
            final var expected = new VoronoiDiagram2D(sites);
            final var diagram = new VoronoiDiagramND<>(sites);

            assertEquals(2, diagram.getDimensions());
            assertEquals(expected.getNumSites(), diagram.getNumSites());
            assertEquals(expected.getNumDistinctSites(), diagram.getNumDistinctSites());
            assertEquals(expected.getVertices().size(), diagram.getVertices().size());
            for (final var vertex : expected.getVertices()) {
                assertTrue(containsVertex(diagram.getVertices(), vertex.getInhomX(), vertex.getInhomY()));
            }
            for (var i = 0; i < sites.size(); i++) {
                final var expectedCell = expected.getCell(i);
                final var cell = diagram.getCell(i);
                assertEquals(expectedCell.isBounded(), cell.isBounded());
                assertEquals(new TreeSet<>(expectedCell.getNeighbors()), new TreeSet<>(cell.getNeighbors()));
                assertEquals(expectedCell.getVertices().size(), cell.getVertices().size());
            }
        }
    }

    @Test
    void constructor_when3DRandomSites_matchesVoronoiDiagram3D() throws Exception {
        final var random = new Random(SEED);
        for (var iter = 0; iter < 3; iter++) {
            final var sites = new ArrayList<Point3D>();
            for (var i = 0; i < 40; i++) {
                sites.add(new InhomogeneousPoint3D(random.nextDouble(), random.nextDouble(), random.nextDouble()));
            }
            final var expected = new VoronoiDiagram3D(sites);
            final var diagram = new VoronoiDiagramND<>(sites);

            assertEquals(3, diagram.getDimensions());
            assertEquals(expected.getVertices().size(), diagram.getVertices().size());
            for (final var vertex : expected.getVertices()) {
                assertTrue(containsVertex(diagram.getVertices(), vertex.getInhomX(), vertex.getInhomY(),
                        vertex.getInhomZ()));
            }
            for (var i = 0; i < sites.size(); i++) {
                final var expectedCell = expected.getCell(i);
                final var cell = diagram.getCell(i);
                assertEquals(expectedCell.isBounded(), cell.isBounded());
                assertEquals(new TreeSet<>(expectedCell.getNeighbors()), new TreeSet<>(cell.getNeighbors()));
            }
        }
    }

    @Test
    void constructor_when4DAnd5DRandomSites_verticesAreEquidistantToSimplexSitesAndNoSiteIsCloser()
            throws Exception {
        final var random = new Random(SEED);
        for (var d = 4; d <= 5; d++) {
            final var sites = randomSites(random, 25, d);
            final var diagram = new VoronoiDiagramND<>(sites);

            assertEquals(d, diagram.getDimensions());
            assertFalse(diagram.getVertices().isEmpty());
            for (final var simplex : diagram.getDelaunaySimplices()) {
                assertEquals(d + 1, simplex.length);
            }
            for (final var cell : diagram.getCells()) {
                for (var k = 0; k < cell.getVertexIndices().size(); k++) {
                    final var vertex = cell.getVertices().get(k);
                    final var radius = distance(vertex, cell.getSite());
                    for (final var site : sites) {
                        assertTrue(distance(vertex, site) >= radius - TOLERANCE);
                    }
                }
            }
            for (final var simplex : diagram.getDelaunaySimplices()) {
                final var centre = circumcentreOf(diagram, simplex);
                final var radius = distance(centre, sites.get(simplex[0]));
                for (final var index : simplex) {
                    assertEquals(radius, distance(centre, sites.get(index)), TOLERANCE);
                }
            }
        }
    }

    @Test
    void isInside_whenRandomQueries_onlyCellOfNearestSiteContainsQuery() throws Exception {
        final var random = new Random(SEED);
        final var sites = randomSites(random, 30, 4);
        final var diagram = new VoronoiDiagramND<>(sites);

        for (var i = 0; i < 200; i++) {
            final var query = randomSites(random, 1, 4).getFirst();
            final var nearest = bruteForceNearest(sites, query);
            var count = 0;
            for (final var cell : diagram.getCells()) {
                if (cell.isInside(query, 0.0)) {
                    count++;
                    assertEquals(nearest, cell.getSiteIndex());
                }
            }
            assertEquals(1, count);
        }
    }

    @Test
    void isBounded_whenSquareCornersAndCentre_onlyCentreIsBounded() throws Exception {
        final var diagram = new VoronoiDiagramND<>(List.of(point(0, 0), point(1, 0), point(0, 1), point(1, 1),
                point(0.5, 0.5)));

        assertTrue(diagram.getCell(4).isBounded());
        for (var i = 0; i < 4; i++) {
            assertFalse(diagram.getCell(i).isBounded());
        }
    }

    @Test
    void isBounded_whenHypercubeCornersAndCentre_onlyCentreIsBounded() throws Exception {
        final var sites = new ArrayList<PointND>();
        for (var mask = 0; mask < 16; mask++) {
            sites.add(point((mask & 1), (mask >> 1 & 1), (mask >> 2 & 1), (mask >> 3 & 1)));
        }
        sites.add(point(0.5, 0.5, 0.5, 0.5));
        final var diagram = new VoronoiDiagramND<>(sites);

        assertTrue(diagram.getCell(16).isBounded());
        for (var i = 0; i < 16; i++) {
            assertFalse(diagram.getCell(i).isBounded());
        }
        assertEquals(16, diagram.getCell(16).getNeighbors().size());
    }

    @Test
    void findNearestSiteIndex_whenRandomQueries_matchesBruteForce() throws Exception {
        final var random = new Random(SEED);
        for (var d = 2; d <= 5; d++) {
            final var sites = randomSites(random, 40, d);
            final var diagram = new VoronoiDiagramND<>(sites);
            for (var i = 0; i < 50; i++) {
                final var query = randomSites(random, 1, d).getFirst();
                final var expected = bruteForceNearest(sites, query);
                assertEquals(expected, diagram.findNearestSiteIndex(query));
                assertSame(sites.get(expected), diagram.findNearestSite(query));
            }
        }
    }

    @Test
    void constructor_whenDuplicatedSites_mergesThemIntoFirstOccurrence() throws Exception {
        final var random = new Random(SEED);
        final var sites = randomSites(random, 10, 3);
        sites.add(point(sites.get(2).getInhomogeneousCoordinate(0), sites.get(2).getInhomogeneousCoordinate(1),
                sites.get(2).getInhomogeneousCoordinate(2)));
        final var diagram = new VoronoiDiagramND<>(sites);

        assertEquals(11, diagram.getNumSites());
        assertEquals(10, diagram.getNumDistinctSites());
        assertSame(diagram.getCell(2), diagram.getCell(10));
        assertEquals(2, diagram.getCell(10).getSiteIndex());
        assertEquals(2, diagram.findNearestSiteIndex(sites.get(10)));
        for (final var cell : diagram.getCells()) {
            assertFalse(cell.getNeighbors().contains(10));
        }
    }

    @Test
    void constructor_whenNegativeZeroDuplicate_mergesThem() throws Exception {
        final var diagram = new VoronoiDiagramND<>(List.of(point(0, 0), point(-0.0, 0), point(1, 0), point(0, 1)));

        assertEquals(3, diagram.getNumDistinctSites());
        assertSame(diagram.getCell(0), diagram.getCell(1));
    }

    @Test
    void constructor_whenInvalidSites_throwsExpectedExceptions() {
        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagramND<PointND>(null));
        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagramND<PointND>(List.of()));
        assertThrows(IllegalArgumentException.class,
                () -> new VoronoiDiagramND<PointND>(List.of(point(0, 0), point(1, 0, 0), point(0, 1))));
        // not enough distinct sites
        assertThrows(VoronoiException.class,
                () -> new VoronoiDiagramND<>(List.of(point(0, 0), point(1, 0), point(1, 0))));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagramND<>(List.of(point(0, 0), point(1, 0))));
        // non-finite
        assertThrows(VoronoiException.class, () -> new VoronoiDiagramND<>(
                List.of(point(0, 0), point(1, 0), point(0, 1), point(Double.NaN, 1))));
        // degenerate: all sites on a line
        assertThrows(VoronoiException.class, () -> new VoronoiDiagramND<>(
                List.of(point(0, 0), point(1, 1), point(2, 2), point(3, 3))));
        // degenerate: all sites on a hyperplane in 3D
        assertThrows(VoronoiException.class, () -> new VoronoiDiagramND<>(
                List.of(point(0, 0, 0), point(1, 0, 0), point(0, 1, 0), point(1, 1, 0), point(2, 3, 0))));
    }

    @Test
    void constructor_whenDimensionsAreOutOfRange_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class,
                () -> new VoronoiDiagramND<>(List.of(point(0), point(1), point(2))));
        final var sites = new ArrayList<PointND>();
        for (var i = 0; i < 10; i++) {
            final var coordinates = new double[9];
            coordinates[i % 9] = 1.0 + i;
            sites.add(PointND.create(coordinates));
        }
        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagramND<>(sites));
    }

    @Test
    void constructor_whenSameSites_isDeterministic() throws Exception {
        final var sites = randomSites(new Random(SEED), 25, 4);
        final var first = new VoronoiDiagramND<>(sites);
        final var second = new VoronoiDiagramND<>(sites);

        assertEquals(first.getVertices().size(), second.getVertices().size());
        for (var i = 0; i < first.getVertices().size(); i++) {
            assertArrayEquals(first.getVertices().get(i), second.getVertices().get(i));
        }
        assertEquals(first.getDelaunaySimplices().size(), second.getDelaunaySimplices().size());
        for (var i = 0; i < first.getDelaunaySimplices().size(); i++) {
            assertArrayEquals(first.getDelaunaySimplices().get(i), second.getDelaunaySimplices().get(i));
        }
    }

    @Test
    void getters_whenCalled_returnConsistentDefensiveData() throws Exception {
        final var sites = randomSites(new Random(SEED), 12, 3);
        final var diagram = new VoronoiDiagramND<>(sites);

        assertEquals(sites, diagram.getSites());
        assertThrows(UnsupportedOperationException.class, () -> diagram.getSites().clear());
        assertThrows(UnsupportedOperationException.class, () -> diagram.getCells().clear());
        assertEquals(12, diagram.getCells().size());
        assertSame(diagram.getCells().get(3), diagram.getCell(3));
        assertThrows(IndexOutOfBoundsException.class, () -> diagram.getCell(12));

        final var vertices = diagram.getVertices();
        vertices.getFirst()[0] = Double.NaN;
        assertFalse(Double.isNaN(diagram.getVertices().getFirst()[0]));

        final var simplices = diagram.getDelaunaySimplices();
        final var original = simplices.getFirst()[0];
        simplices.getFirst()[0] = -5;
        assertEquals(original, diagram.getDelaunaySimplices().getFirst()[0]);
        assertNotSame(simplices, diagram.getDelaunaySimplices());
    }

    @Test
    void findNearestSiteIndex_whenInvalidQuery_throwsIllegalArgumentException() throws Exception {
        final var diagram = new VoronoiDiagramND<>(List.of(point(0, 0), point(1, 0), point(0, 1), point(1, 1)));

        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(null));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(point(0, 0, 0)));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(point(Double.NaN, 0)));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSite(point(Double.POSITIVE_INFINITY, 0)));
    }

    @Test
    void getClippedCells_whenRandomSites_tileTheBox() throws Exception {
        final var random = new Random(SEED);
        for (var d = 2; d <= 4; d++) {
            final var sites = randomSites(random, 12, d);
            final var diagram = new VoronoiDiagramND<>(sites);
            final var lo = new double[d];
            final var hi = new double[d];
            var boxVolume = 1.0;
            for (var j = 0; j < d; j++) {
                lo[j] = -0.2;
                hi[j] = 1.3;
                boxVolume *= hi[j] - lo[j];
            }
            final var box = new BoxND(lo, hi);

            final var clippedCells = diagram.getClippedCells(box);

            assertEquals(sites.size(), clippedCells.size());
            var total = 0.0;
            for (final var clipped : clippedCells) {
                total += clipped.getVolume();
            }
            assertEquals(boxVolume, total, 1e-6);

            for (var q = 0; q < 50; q++) {
                final var coordinates = new double[d];
                for (var j = 0; j < d; j++) {
                    coordinates[j] = lo[j] + random.nextDouble() * (hi[j] - lo[j]);
                }
                final var query = point(coordinates);
                final var nearest = bruteForceNearest(sites, query);
                var count = 0;
                for (var i = 0; i < sites.size(); i++) {
                    final var inside = isInsideHalfSpaces(clippedCells.get(i), coordinates);
                    if (inside) {
                        count++;
                        assertEquals(nearest, i);
                    }
                }
                assertEquals(1, count);
            }
        }
    }

    @Test
    void getClippedCells_whenVerticesAreChecked_satisfyEveryHalfSpace() throws Exception {
        final var random = new Random(SEED);
        final var diagram = new VoronoiDiagramND<>(randomSites(random, 15, 3));
        final var box = new BoxND(new double[]{0, 0, 0}, new double[]{1, 1, 1});

        for (final var clipped : diagram.getClippedCells(box)) {
            for (final var vertex : clipped.vertices()) {
                assertTrue(isInsideHalfSpaces(clipped, vertex));
            }
        }
    }

    @Test
    void getClippedCells_whenDuplicatedSites_sharesClippedCell() throws Exception {
        final var sites = new ArrayList<>(List.of(point(0, 0), point(1, 0), point(0, 1), point(1, 1)));
        sites.add(point(0, 0));
        final var diagram = new VoronoiDiagramND<>(sites);

        final var clippedCells = diagram.getClippedCells(new BoxND(new double[]{-1, -1}, new double[]{2, 2}));

        assertEquals(5, clippedCells.size());
        assertSame(clippedCells.getFirst(), clippedCells.get(4));
    }

    @Test
    void getClippedCells_whenBoxIsNull_throwsIllegalArgumentException() throws Exception {
        final var diagram = new VoronoiDiagramND<>(randomSites(new Random(SEED), 6, 2));

        assertThrows(IllegalArgumentException.class, () -> diagram.getClippedCells(null));
    }

    @Test
    void getClippedCells_when4DHypercubeSites_returnsUnitVolumes() throws Exception {
        final var sites = new ArrayList<PointND>();
        for (var i = 0; i < 16; i++) {
            sites.add(point(i & 1, i >> 1 & 1, i >> 2 & 1, i >> 3 & 1));
        }
        final var diagram = new VoronoiDiagramND<>(sites);

        final var clippedCells = diagram.getClippedCells(new BoxND(new double[]{-0.5, -0.5, -0.5, -0.5},
                new double[]{1.5, 1.5, 1.5, 1.5}));

        for (final var clipped : clippedCells) {
            assertEquals(1.0, clipped.getVolume(), 1e-9);
            assertEquals(16, clipped.vertices().size());
        }
    }

    private static PointND point(final double... coordinates) {
        return new InhomogeneousPointND(coordinates);
    }

    private static List<PointND> randomSites(final Random random, final int n, final int d) {
        final var result = new ArrayList<PointND>(n);
        for (var i = 0; i < n; i++) {
            final var coordinates = new double[d];
            for (var j = 0; j < d; j++) {
                coordinates[j] = random.nextDouble();
            }
            result.add(point(coordinates));
        }
        return result;
    }

    private static boolean isInsideHalfSpaces(final VoronoiCellND.ClippedCell clipped, final double[] x) {
        for (final var halfSpace : clipped.halfSpaces()) {
            var value = -halfSpace[x.length];
            for (var j = 0; j < x.length; j++) {
                value += halfSpace[j] * x[j];
            }
            if (value > 1e-9) {
                return false;
            }
        }
        return !clipped.isEmpty();
    }

    private static double distance(final double[] vertex, final PointND site) {
        var sum = 0.0;
        for (var j = 0; j < vertex.length; j++) {
            final var diff = vertex[j] - site.getInhomogeneousCoordinate(j);
            sum += diff * diff;
        }
        return Math.sqrt(sum);
    }

    private static int bruteForceNearest(final List<PointND> sites, final PointND query) {
        var best = -1;
        var bestDistance = Double.POSITIVE_INFINITY;
        for (var i = 0; i < sites.size(); i++) {
            final var distance = sites.get(i).distanceTo(query);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = i;
            }
        }
        return best;
    }

    private static boolean containsVertex(final List<double[]> vertices, final double... expected) {
        for (final var vertex : vertices) {
            var close = true;
            for (var j = 0; j < expected.length; j++) {
                close = close && Math.abs(vertex[j] - expected[j]) <= TOLERANCE;
            }
            if (close) {
                return true;
            }
        }
        return false;
    }

    /**
     * Finds the Voronoi vertex that is equidistant to all the sites of a simplex, among the vertices of the cell of
     * its first site.
     */
    private static double[] circumcentreOf(final VoronoiDiagramND<PointND> diagram, final int[] simplex) {
        final var cell = diagram.getCell(simplex[0]);
        final var sites = diagram.getSites();
        for (final var vertex : cell.getVertices()) {
            final var radius = distance(vertex, sites.get(simplex[0]));
            var equidistant = true;
            for (final var index : simplex) {
                equidistant = equidistant && Math.abs(distance(vertex, sites.get(index)) - radius) <= TOLERANCE;
            }
            if (equidistant) {
                return vertex;
            }
        }
        throw new AssertionError("circumcentre not found");
    }
}
