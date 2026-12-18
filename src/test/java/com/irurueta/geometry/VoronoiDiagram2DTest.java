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
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiDiagram2D}.
 */
class VoronoiDiagram2DTest {

    /**
     * Absolute error tolerated in the tests.
     */
    /**
     * Minimum excess distance of a site, over the nearest one, for a query to be required outside its cell.
     */
    private static final double PARTITION_MARGIN = 1e-3;

    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Relative error tolerated when comparing distances of points that might be far from the sites.
     */
    private static final double RELATIVE_ERROR = 1e-8;

    /**
     * Size of the area where random sites are generated.
     */
    private static final double AREA_SIZE = 100.0;

    /**
     * Number of random sites used by most tests.
     */
    private static final int NUM_SITES = 60;

    /**
     * Number of random queries used by the tests.
     */
    private static final int NUM_QUERIES = 400;

    /**
     * Coordinate of a box far away from all sites.
     */
    private static final double FAR = 1e6;

    /**
     * Seed of the random generator.
     */
    private static final long SEED = 20260706L;

    /**
     * Side of the square grid used by the tests (number of sites per side).
     */
    private static final int GRID_SIDE = 5;

    /**
     * Side of the hexagonal grid used by the tests (number of sites per side).
     */
    private static final int HEX_SIDE = 6;

    /**
     * Checks that all Voronoi vertices are equidistant to at least 3 sites and no site is closer.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVertices_whenRandomSites_areEquidistantToThreeSitesAndNoSiteIsCloser() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);

        assertFalse(diagram.getVertices().isEmpty());
        for (final var vertex : diagram.getVertices()) {
            var min = Double.POSITIVE_INFINITY;
            for (final var site : sites) {
                min = Math.min(min, site.distanceTo(vertex));
            }
            var closest = 0;
            for (final var site : sites) {
                if (site.distanceTo(vertex) <= min + RELATIVE_ERROR * (1.0 + min)) {
                    closest++;
                }
            }
            assertTrue(closest >= 3);
        }
    }

    /**
     * Checks that edges lie on the perpendicular bisector of their left and right sites, are oriented with the left
     * site at their left and have no closer site.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getEdges_whenRandomSites_lieOnPerpendicularBisectors() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);

        assertEdgesAreBisectors(new VoronoiDiagram2D(sites), sites);
    }

    /**
     * Checks that edges of colinear sites are lines on the perpendicular bisectors.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getEdges_whenColinearSites_lieOnPerpendicularBisectors() throws VoronoiException {
        final var sites = colinearSites();

        assertEdgesAreBisectors(new VoronoiDiagram2D(sites), sites);
    }

    /**
     * Checks the structure of cells: number of vertices, edges and neighbours, and the sites at both sides of each
     * edge.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getCells_whenRandomSites_areConsistentWithEdgesAndNeighbors() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));

        for (var i = 0; i < diagram.getNumSites(); i++) {
            final var cell = diagram.getCell(i);
            assertEquals(i, cell.getSiteIndex());
            final var numEdges = cell.getEdgeIndices().size();
            assertEquals(cell.isBounded() ? cell.getVertexIndices().size() : cell.getVertexIndices().size() + 1,
                    numEdges);
            assertEquals(numEdges, cell.getNeighbors().size());
            for (var k = 0; k < numEdges; k++) {
                final var edge = diagram.getEdges().get(cell.getEdgeIndices().get(k));
                assertEquals(Set.of(i, cell.getNeighbors().get(k)), Set.of(edge.getLeftSite(), edge.getRightSite()));
            }
            assertEquals(cell.getVertexIndices().size(), cell.getVertices().size());
        }
    }

    /**
     * Checks that the nearest site found with the k-D tree is as close as the one found with brute force, and that
     * the cell of the nearest site contains the query.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenRandomQueries_matchesBruteForce() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);
        final var random = new Random(SEED + 1);

        for (var i = 0; i < NUM_QUERIES; i++) {
            final var query = new InhomogeneousPoint2D(random.nextDouble() * 1.4 * AREA_SIZE - 0.2 * AREA_SIZE,
                    random.nextDouble() * 1.4 * AREA_SIZE - 0.2 * AREA_SIZE);

            final var index = diagram.findNearestSiteIndex(query);

            assertEquals(bruteForceDistance(sites, query), sites.get(index).distanceTo(query), ABSOLUTE_ERROR);
            assertTrue(diagram.getCell(index).isInside(query));
            // the query belongs only to the cell of its nearest site
            final var min = bruteForceDistance(sites, query);
            for (var j = 0; j < sites.size(); j++) {
                if (sites.get(j).distanceTo(query) > min + PARTITION_MARGIN) {
                    assertFalse(diagram.getCell(j).isInside(query));
                }
            }
        }
    }

    /**
     * Checks that a single clipped cell matches the corresponding element of all the clipped cells.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCell_whenRandomSites_matchesGetClippedCells() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));
        final var box = new Box2D(new InhomogeneousPoint2D(10.0, 10.0), new InhomogeneousPoint2D(90.0, 90.0));

        final var all = diagram.getClippedCells(box);
        for (var i = 0; i < NUM_SITES; i++) {
            final var expected = all.get(i);
            final var actual = diagram.getClippedCell(i, box);
            if (expected == null) {
                assertNull(actual);
            } else {
                assertNotNull(actual);
                assertEquals(area(expected), area(actual), ABSOLUTE_ERROR);
            }
        }
        assertThrows(IllegalArgumentException.class, () -> diagram.getClippedCell(0, null));
        assertThrows(IndexOutOfBoundsException.class, () -> diagram.getClippedCell(NUM_SITES, box));
    }

    /**
     * Checks that the nearest site is returned as a copy equal to the site at the nearest index, and that invalid
     * points are rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSite_whenQuery_returnsCopyOfNearestSite() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);
        final var query = new InhomogeneousPoint2D(42.0, 17.0);

        final var nearest = diagram.findNearestSite(query);

        assertTrue(nearest.equals(sites.get(diagram.findNearestSiteIndex(query)), 0.0));
        assertNotSame(nearest, diagram.findNearestSite(query));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSite(null));
    }

    /**
     * Checks that the line of each edge contains its finite points and is the bisector of both sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getLine_whenRandomSites_isBisectorContainingEdge() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);

        for (final var edge : diagram.getEdges()) {
            final var line = edge.getLine();
            assertTrue(line.isLocus(edge.getAnchor(), ABSOLUTE_ERROR));
            if (edge.getStart() != null) {
                assertTrue(line.isLocus(edge.getStart(), ABSOLUTE_ERROR));
            }
            if (edge.getEnd() != null) {
                assertTrue(line.isLocus(edge.getEnd(), ABSOLUTE_ERROR));
            }
            final var left = sites.get(edge.getLeftSite());
            final var right = sites.get(edge.getRightSite());
            final var middle = new InhomogeneousPoint2D(0.5 * (left.getInhomX() + right.getInhomX()),
                    0.5 * (left.getInhomY() + right.getInhomY()));
            assertTrue(line.isLocus(middle, ABSOLUTE_ERROR));
        }
    }

    /**
     * Checks that unbounded cells expose the directions of their boundary rays, which match the rays of their
     * first and last edges, and that bounded cells and cells of colinear sites have none.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getStartRayDirection_whenRandomSites_matchesBoundaryEdges() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));

        var unbounded = 0;
        for (final var cell : diagram.getCells()) {
            final var start = cell.getStartRayDirection();
            final var end = cell.getEndRayDirection();
            if (cell.isBounded()) {
                assertNull(start);
                assertNull(end);
                continue;
            }
            unbounded++;
            assertEquals(1.0, Math.hypot(start[0], start[1]), ABSOLUTE_ERROR);
            assertEquals(1.0, Math.hypot(end[0], end[1]), ABSOLUTE_ERROR);
            final var first = diagram.getEdges().get(cell.getEdgeIndices().getFirst());
            final var last = diagram.getEdges().get(cell.getEdgeIndices().getLast());
            assertTrue(first.isRay());
            assertTrue(last.isRay());
            // a ray extends to infinity along its direction when it leaves a vertex, and against it otherwise
            final var firstSign = first.getStart() != null ? 1.0 : -1.0;
            final var lastSign = last.getStart() != null ? 1.0 : -1.0;
            assertEquals(firstSign * first.getDirectionX(), start[0], ABSOLUTE_ERROR);
            assertEquals(firstSign * first.getDirectionY(), start[1], ABSOLUTE_ERROR);
            assertEquals(lastSign * last.getDirectionX(), end[0], ABSOLUTE_ERROR);
            assertEquals(lastSign * last.getDirectionY(), end[1], ABSOLUTE_ERROR);
            // copies are returned
            start[0] = Double.NaN;
            assertFalse(Double.isNaN(cell.getStartRayDirection()[0]));
        }
        assertTrue(unbounded > 0);

        final var colinear = new VoronoiDiagram2D(colinearSites());
        for (final var cell : colinear.getCells()) {
            assertNull(cell.getStartRayDirection());
            assertNull(cell.getEndRayDirection());
        }
    }

    /**
     * Checks that nearest site queries work when all sites are colinear.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenColinearSites_returnsClosestSite() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(colinearSites());

        assertEquals(0, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(10.0, 5.0)));
        assertEquals(1, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(-4.0, 7.0)));
        assertEquals(2, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(1.2, -3.0)));
        assertEquals(0, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(2.4, 0.0)));
    }

    /**
     * Checks that nearest site queries work with exactly 2 sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenTwoSites_returnsClosestSite() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(twoSites());

        assertEquals(0, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(0.5, 0.4)));
        assertEquals(1, diagram.findNearestSiteIndex(new InhomogeneousPoint2D(3.0, 3.0)));
    }

    /**
     * Checks that invalid queries are rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenPointIsNullOrAtInfinity_throwsIllegalArgumentException()
            throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(twoSites());
        final var infinity = new HomogeneousPoint2D(1.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(null));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(infinity));
    }

    /**
     * Checks that clipped cells tile a box containing all the sites: areas add up to the area of the box and each
     * point of the box belongs to a single polygon.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenBoxContainsAllSites_tilesTheBox() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));

        final var polygons = assertTilesBox(diagram, new Box2D(new InhomogeneousPoint2D(-10.0, -10.0),
                new InhomogeneousPoint2D(AREA_SIZE + 10.0, AREA_SIZE + 10.0)));

        assertEquals(NUM_SITES, polygons.size());
        assertTrue(polygons.stream().allMatch(polygon -> polygon != null));
    }

    /**
     * Checks that clipped cells tile a box covering only part of the sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenBoxCoversPartOfTheSites_tilesTheBox() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));

        assertTilesBox(diagram, new Box2D(new InhomogeneousPoint2D(20.0, 30.0), new InhomogeneousPoint2D(60.0, 70.0)));
    }

    /**
     * Checks that clipped cells tile a box when all sites are colinear.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenColinearSites_tilesTheBox() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(colinearSites());

        final var polygons = assertTilesBox(diagram,
                new Box2D(new InhomogeneousPoint2D(-2.0, -2.0), new InhomogeneousPoint2D(4.0, 2.0)));

        assertEquals(24.0, polygons.stream().mapToDouble(VoronoiDiagram2DTest::area).sum(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that clipped cells tile a box when there are exactly 2 sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenTwoSites_tilesTheBox() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(twoSites());

        final var polygons = assertTilesBox(diagram,
                new Box2D(new InhomogeneousPoint2D(-1.0, -1.0), new InhomogeneousPoint2D(3.0, 3.0)));

        assertEquals(2, polygons.size());
        assertEquals(8.0, area(polygons.get(0)), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a null box is rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenBoxIsNull_throwsIllegalArgumentException() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(twoSites());

        assertThrows(IllegalArgumentException.class, () -> diagram.getClippedCells(null));
    }

    /**
     * Checks Euler relations: {@code T = 2N - n - 2} triangles, {@code L = 3N - n - 3} edges, unbounded cells are
     * the ones of the sites on the convex hull and cells have 6 edges at most on average.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenRandomSites_satisfiesEulerRelations() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);

        final var hull = convexHull(sites);
        final var unbounded = new HashSet<Integer>();
        var totalEdges = 0;
        for (var i = 0; i < NUM_SITES; i++) {
            if (!diagram.getCell(i).isBounded()) {
                unbounded.add(i);
            }
            totalEdges += diagram.getCell(i).getEdgeIndices().size();
        }

        assertEquals(hull, unbounded);
        assertEquals(2 * NUM_SITES - hull.size() - 2, diagram.getDelaunayTriangles().size());
        assertEquals(diagram.getDelaunayTriangles().size(), diagram.getVertices().size());
        assertEquals(3 * NUM_SITES - hull.size() - 3, diagram.getEdges().size());
        assertTrue((double) totalEdges / NUM_SITES <= 6.0);
    }

    /**
     * Checks the diagram of a square grid, whose sites are cocircular: interior cells are unit squares with 4
     * neighbours (diagonal sites only touch the cell at a vertex), vertices are merged and cells of the boundary
     * sites are unbounded.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSquareGrid_interiorCellsAreUnitSquares() throws VoronoiException {
        final var sites = new ArrayList<Point2D>();
        for (var i = 0; i < GRID_SIDE; i++) {
            for (var j = 0; j < GRID_SIDE; j++) {
                sites.add(new InhomogeneousPoint2D(i, j));
            }
        }

        final var diagram = new VoronoiDiagram2D(sites);

        final var center = diagram.getCell(2 * GRID_SIDE + 2);
        assertTrue(center.isBounded());
        assertEquals(4, center.getVertexIndices().size());
        assertEquals(1.0, center.getArea(), ABSOLUTE_ERROR);
        assertEquals(Set.of(7, 17, 11, 13), new HashSet<>(center.getNeighbors()));
        assertEquals((GRID_SIDE - 1) * (GRID_SIDE - 1), diagram.getVertices().size());
        var bounded = 0;
        for (final var cell : diagram.getCells()) {
            if (cell.isBounded()) {
                bounded++;
                assertEquals(1.0, cell.getArea(), ABSOLUTE_ERROR);
            }
        }
        assertEquals((GRID_SIDE - 2) * (GRID_SIDE - 2), bounded);
    }

    /**
     * Checks the diagram of a hexagonal (triangular) lattice: interior cells are regular hexagons.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenHexagonalGrid_interiorCellsAreRegularHexagons() throws VoronoiException {
        final var height = Math.sqrt(3.0) / 2.0;
        final var sites = new ArrayList<Point2D>();
        for (var j = 0; j < HEX_SIDE; j++) {
            for (var i = 0; i < HEX_SIDE; i++) {
                sites.add(new InhomogeneousPoint2D(i + 0.5 * j, j * height));
            }
        }

        final var diagram = new VoronoiDiagram2D(sites);

        for (var j = 1; j < HEX_SIDE - 1; j++) {
            for (var i = 1; i < HEX_SIDE - 1; i++) {
                final var cell = diagram.getCell(j * HEX_SIDE + i);
                assertTrue(cell.isBounded());
                assertEquals(6, cell.getVertexIndices().size());
                assertEquals(6, cell.getNeighbors().size());
                assertEquals(height, cell.getArea(), ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks the diagram of the vertices of a regular hexagon and its centre.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenHexagonAndCentre_centreCellIsRegularHexagon() throws VoronoiException {
        final var sites = new ArrayList<Point2D>();
        sites.add(new InhomogeneousPoint2D(0.0, 0.0));
        for (var k = 0; k < 6; k++) {
            final var angle = k * Math.PI / 3.0;
            sites.add(new InhomogeneousPoint2D(Math.cos(angle), Math.sin(angle)));
        }

        final var diagram = new VoronoiDiagram2D(sites);

        final var center = diagram.getCell(0);
        assertTrue(center.isBounded());
        assertEquals(6, center.getVertexIndices().size());
        assertEquals(Math.sqrt(3.0) / 2.0, center.getArea(), ABSOLUTE_ERROR);
        for (final var vertex : center.getVertices()) {
            assertEquals(1.0 / Math.sqrt(3.0), vertex.distanceTo(sites.get(0)), ABSOLUTE_ERROR);
        }
        assertEquals(6, diagram.getVertices().size());
        for (var k = 1; k <= 6; k++) {
            final var cell = diagram.getCell(k);
            assertFalse(cell.isBounded());
            assertEquals(2, cell.getVertexIndices().size());
            assertEquals(3, cell.getEdgeIndices().size());
        }
    }

    /**
     * Checks the diagram of colinear sites: no vertices nor triangles, all cells unbounded and edges that are lines.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenColinearSites_buildsStripsSeparatedByLines() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(colinearSites());

        assertTrue(diagram.areSitesColinear());
        assertTrue(diagram.getVertices().isEmpty());
        assertTrue(diagram.getDelaunayTriangles().isEmpty());
        assertEquals(2, diagram.getEdges().size());
        final var anchors = new HashSet<Double>();
        for (final var edge : diagram.getEdges()) {
            assertTrue(edge.isLine());
            anchors.add(edge.getAnchor().getInhomX());
        }
        assertEquals(Set.of(0.5, 2.0), anchors);
        for (final var cell : diagram.getCells()) {
            assertFalse(cell.isBounded());
            assertTrue(cell.getVertexIndices().isEmpty());
            assertEquals(Double.POSITIVE_INFINITY, cell.getArea());
        }
        assertEquals(List.of(2), diagram.getCell(0).getNeighbors());
        assertEquals(List.of(2), diagram.getCell(1).getNeighbors());
        assertEquals(Set.of(0, 1), new HashSet<>(diagram.getCell(2).getNeighbors()));
        assertEquals(2, diagram.getCell(2).getEdgeIndices().size());
    }

    /**
     * Checks the diagram of exactly 2 distinct sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenTwoSites_buildsTwoHalfPlanesSeparatedByALine() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(twoSites());

        assertTrue(diagram.areSitesColinear());
        assertEquals(1, diagram.getEdges().size());
        final var edge = diagram.getEdges().getFirst();
        assertTrue(edge.isLine());
        assertEquals(1.0, edge.getAnchor().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.0, edge.getAnchor().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(List.of(1), diagram.getCell(0).getNeighbors());
        assertEquals(List.of(0), diagram.getCell(1).getNeighbors());
        assertFalse(diagram.getCell(0).isBounded());
        assertFalse(diagram.getCell(1).isBounded());
    }

    /**
     * Checks that duplicated sites share the cell of the first occurrence.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenDuplicatedSites_mapsThemToFirstOccurrenceCell() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var duplicated = new ArrayList<>(sites);
        duplicated.add(new InhomogeneousPoint2D(sites.get(0)));
        duplicated.add(new InhomogeneousPoint2D(sites.get(3)));

        final var diagram = new VoronoiDiagram2D(duplicated);
        final var reference = new VoronoiDiagram2D(sites);

        assertEquals(NUM_SITES + 2, diagram.getNumSites());
        assertEquals(NUM_SITES, diagram.getNumDistinctSites());
        assertSame(diagram.getCell(0), diagram.getCell(NUM_SITES));
        assertSame(diagram.getCell(3), diagram.getCell(NUM_SITES + 1));
        assertEquals(0, diagram.getCell(NUM_SITES).getSiteIndex());
        assertEquals(reference.getVertices().size(), diagram.getVertices().size());
        assertEquals(reference.getEdges().size(), diagram.getEdges().size());
        assertEquals(0, diagram.findNearestSiteIndex(sites.get(0)));
        final var box = new Box2D(new InhomogeneousPoint2D(-10.0, -10.0),
                new InhomogeneousPoint2D(AREA_SIZE + 10.0, AREA_SIZE + 10.0));
        final var polygons = diagram.getClippedCells(box);
        assertSame(polygons.get(0), polygons.get(NUM_SITES));
    }

    /**
     * Checks that duplicated colinear sites share the cell of the first occurrence.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenDuplicatedColinearSites_mapsThemToFirstOccurrenceCell() throws VoronoiException {
        final var sites = new ArrayList<>(colinearSites());
        sites.add(new InhomogeneousPoint2D(sites.get(1)));

        final var diagram = new VoronoiDiagram2D(sites);

        assertEquals(3, diagram.getNumDistinctSites());
        assertSame(diagram.getCell(1), diagram.getCell(3));
        assertEquals(2, diagram.getEdges().size());
    }

    /**
     * Checks that a null list of sites is rejected.
     */
    @Test
    void constructor_whenSitesAreNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagram2D(null));
    }

    /**
     * Checks that lists containing null sites are rejected.
     */
    @Test
    void constructor_whenASiteIsNull_throwsIllegalArgumentException() {
        final var sites = new ArrayList<Point2D>(twoSites());
        sites.add(null);

        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagram2D(sites));
    }

    /**
     * Checks that empty lists and lists with a single distinct site are rejected.
     */
    @Test
    void constructor_whenLessThanTwoDistinctSites_throwsVoronoiException() {
        final var empty = List.<Point2D>of();
        final var single = List.<Point2D>of(new InhomogeneousPoint2D(1.0, 1.0));
        final var repeated = List.<Point2D>of(new InhomogeneousPoint2D(1.0, 1.0), new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(1.0, 1.0));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(empty));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(single));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(repeated));
    }

    /**
     * Checks that points at infinity are rejected.
     */
    @Test
    void constructor_whenASiteIsAtInfinity_throwsVoronoiException() {
        final var sites = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new HomogeneousPoint2D(1.0, 1.0, 0.0));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(sites));
    }

    /**
     * Checks that sites with non-finite coordinates are rejected.
     */
    @Test
    void constructor_whenASiteIsNotFinite_throwsVoronoiException() {
        final var withNaN = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(1.0, 0.0),
                new InhomogeneousPoint2D(Double.NaN, 1.0));
        final var withInfinity = List.<Point2D>of(new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0), new InhomogeneousPoint2D(1.0, Double.POSITIVE_INFINITY));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(withNaN));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram2D(withInfinity));
    }

    /**
     * Checks that translating the sites does not change the topology nor the areas of the cells.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreTranslated_keepsTopologyAndAreas() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);

        assertSameTopology(new VoronoiDiagram2D(sites),
                new VoronoiDiagram2D(transform(sites, 1.0, 0.0, 1.0, 1000.0, -500.0)), 1.0);
    }

    /**
     * Checks that rotating the sites does not change the topology nor the areas of the cells.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreRotated_keepsTopologyAndAreas() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var angle = Math.toRadians(30.0);

        assertSameTopology(new VoronoiDiagram2D(sites),
                new VoronoiDiagram2D(transform(sites, Math.cos(angle), Math.sin(angle), 1.0, 0.0, 0.0)), 1.0);
    }

    /**
     * Checks that scaling the sites does not change the topology and scales the areas of the cells.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreScaled_keepsTopologyAndScalesAreas() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var scale = 3.0;

        assertSameTopology(new VoronoiDiagram2D(sites),
                new VoronoiDiagram2D(transform(sites, 1.0, 0.0, scale, 0.0, 0.0)), scale * scale);
    }

    /**
     * Checks that building the diagram twice from the same sites produces identical results.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenBuiltTwiceFromSameSites_isDeterministic() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);

        final var first = new VoronoiDiagram2D(sites);
        final var second = new VoronoiDiagram2D(sites);

        assertEquals(first.getVertices().size(), second.getVertices().size());
        for (var i = 0; i < first.getVertices().size(); i++) {
            assertEquals(first.getVertices().get(i).getInhomX(), second.getVertices().get(i).getInhomX());
            assertEquals(first.getVertices().get(i).getInhomY(), second.getVertices().get(i).getInhomY());
        }
        assertEquals(first.getDelaunayTriangles().size(), second.getDelaunayTriangles().size());
        for (var i = 0; i < first.getDelaunayTriangles().size(); i++) {
            assertArrayEquals(first.getDelaunayTriangles().get(i), second.getDelaunayTriangles().get(i));
        }
        assertEquals(first.getEdges().size(), second.getEdges().size());
        for (var i = 0; i < first.getEdges().size(); i++) {
            final var a = first.getEdges().get(i);
            final var b = second.getEdges().get(i);
            assertEquals(a.getStartVertexIndex(), b.getStartVertexIndex());
            assertEquals(a.getEndVertexIndex(), b.getEndVertexIndex());
            assertEquals(a.getLeftSite(), b.getLeftSite());
            assertEquals(a.getRightSite(), b.getRightSite());
        }
        for (var i = 0; i < NUM_SITES; i++) {
            assertEquals(first.getCell(i).getNeighbors(), second.getCell(i).getNeighbors());
        }
    }

    /**
     * Checks that returned sites, vertices and triangles are copies, so modifying them does not alter the diagram.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getSites_whenReturnedDataIsModified_doesNotModifyDiagram() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram2D(sites);

        diagram.getSites().get(0).setInhomogeneousCoordinates(-1000.0, -1000.0);
        diagram.getVertices().get(0).setInhomogeneousCoordinates(-1000.0, -1000.0);
        final var triangle = diagram.getDelaunayTriangles().get(0);
        final var original = triangle.clone();
        triangle[0] = -1;

        assertEquals(sites.get(0).getInhomX(), diagram.getSites().get(0).getInhomX(), 0.0);
        assertNotSame(diagram.getSites().get(0), diagram.getSites().get(0));
        assertTrue(diagram.getVertices().get(0).getInhomX() > -1000.0);
        assertArrayEquals(original, diagram.getDelaunayTriangles().get(0));
        assertThrows(UnsupportedOperationException.class, () -> diagram.getCells().clear());
        assertThrows(UnsupportedOperationException.class, () -> diagram.getEdges().clear());
        assertNotNull(diagram.getCell(0).getSite());
    }

    /**
     * Checks that the cell of a hull site can only be converted into a polygon after clipping it.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void toPolygon_whenCellsOfRandomSites_isOnlyAvailableForBoundedCells() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));

        for (final var cell : diagram.getCells()) {
            if (cell.isBounded()) {
                assertEquals(cell.getArea(), area(cell.toPolygon()), ABSOLUTE_ERROR);
            } else {
                assertThrows(VoronoiException.class, cell::toPolygon);
            }
        }
    }

    /**
     * Checks that clipping cells with a box larger than the diagram keeps bounded cells untouched and that far boxes
     * produce no polygon.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoundedCellAndLargeBox_returnsCellItself() throws VoronoiException {
        final var diagram = new VoronoiDiagram2D(randomSites(NUM_SITES, SEED));
        final var box = new Box2D(new InhomogeneousPoint2D(-AREA_SIZE * 10.0, -AREA_SIZE * 10.0),
                new InhomogeneousPoint2D(AREA_SIZE * 10.0, AREA_SIZE * 10.0));

        for (final var cell : diagram.getCells()) {
            if (cell.isBounded()) {
                assertEquals(cell.getArea(), area(cell.clip(box)), ABSOLUTE_ERROR);
            } else {
                assertNotNull(cell.clip(box));
            }
        }
        assertNull(diagram.getCell(0).clip(new Box2D(new InhomogeneousPoint2D(FAR, FAR),
                new InhomogeneousPoint2D(FAR + 1.0, FAR + 1.0))));
    }

    /**
     * Checks that diagrams of thin clouds are built.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenRandomThinClouds_buildsDiagramWithoutException() throws VoronoiException {
        final var random = new Random(126L);

        for (var iter = 0; iter < 200; iter++) {
            final var n = 4 + random.nextInt(57);
            final var sites = new ArrayList<Point2D>();
            for (var k = 0; k < n; k++) {
                sites.add(new InhomogeneousPoint2D(random.nextDouble(), 0.001 * random.nextDouble()));
            }

            final var diagram = new VoronoiDiagram2D(sites);

            assertFalse(diagram.getVertices().isEmpty());
            assertEquals(n, diagram.getCells().size());
        }
    }


    /**
     * Generates random sites.
     *
     * @param n    number of sites.
     * @param seed seed of the random generator.
     * @return sites inside a square of side {@link #AREA_SIZE}.
     */
    private static List<Point2D> randomSites(final int n, final long seed) {
        final var random = new Random(seed);
        final var result = new ArrayList<Point2D>(n);
        for (var i = 0; i < n; i++) {
            result.add(new InhomogeneousPoint2D(random.nextDouble() * AREA_SIZE, random.nextDouble() * AREA_SIZE));
        }
        return result;
    }

    /**
     * Creates 3 colinear sites located at X coordinates 3, 0 and 1 (in that order) of the X axis.
     *
     * @return sites.
     */
    private static List<Point2D> colinearSites() {
        return List.of(new InhomogeneousPoint2D(3.0, 0.0), new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(1.0, 0.0));
    }

    /**
     * Creates 2 sites at (0, 0) and (2, 2).
     *
     * @return sites.
     */
    private static List<Point2D> twoSites() {
        return List.of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(2.0, 2.0));
    }

    /**
     * Applies a similarity transformation to sites: rotation, scale and translation.
     *
     * @param sites sites to be transformed.
     * @param cos   cosine of the rotation angle.
     * @param sin   sine of the rotation angle.
     * @param scale scale factor.
     * @param tx    translation along X axis.
     * @param ty    translation along Y axis.
     * @return transformed sites.
     */
    private static List<Point2D> transform(final List<Point2D> sites, final double cos, final double sin,
                                           final double scale, final double tx, final double ty) {
        final var result = new ArrayList<Point2D>(sites.size());
        for (final var site : sites) {
            result.add(new InhomogeneousPoint2D(
                    scale * (cos * site.getInhomX() - sin * site.getInhomY()) + tx,
                    scale * (sin * site.getInhomX() + cos * site.getInhomY()) + ty));
        }
        return result;
    }

    /**
     * Distance from a point to the closest site.
     *
     * @param sites sites.
     * @param point point.
     * @return minimum distance.
     */
    private static double bruteForceDistance(final List<Point2D> sites, final Point2D point) {
        var min = Double.POSITIVE_INFINITY;
        for (final var site : sites) {
            min = Math.min(min, site.distanceTo(point));
        }
        return min;
    }

    /**
     * Checks that every edge lies on the bisector of its sites, with the left site at its left.
     *
     * @param diagram diagram to be checked.
     * @param sites   sites used to build the diagram.
     */
    private static void assertEdgesAreBisectors(final VoronoiDiagram2D diagram, final List<Point2D> sites) {
        assertFalse(diagram.getEdges().isEmpty());
        for (final var edge : diagram.getEdges()) {
            final var left = sites.get(edge.getLeftSite());
            final var right = sites.get(edge.getRightSite());
            final var anchor = edge.getAnchor();
            final var distance = left.distanceTo(anchor);
            final var tolerance = RELATIVE_ERROR * (1.0 + distance);

            assertEquals(distance, right.distanceTo(anchor), tolerance);
            assertTrue(bruteForceDistance(sites, anchor) >= distance - tolerance);
            final var norm = left.distanceTo(right);
            final var dot = edge.getDirectionX() * (right.getInhomX() - left.getInhomX())
                    + edge.getDirectionY() * (right.getInhomY() - left.getInhomY());
            assertEquals(0.0, dot / norm, ABSOLUTE_ERROR);
            assertEquals(1.0, Math.hypot(edge.getDirectionX(), edge.getDirectionY()), ABSOLUTE_ERROR);
            final var cross = edge.getDirectionX() * (left.getInhomY() - anchor.getInhomY())
                    - edge.getDirectionY() * (left.getInhomX() - anchor.getInhomX());
            assertTrue(cross > 0.0);
            if (edge.isBounded()) {
                final var end = edge.getEnd();
                assertEquals(left.distanceTo(end), right.distanceTo(end), tolerance);
                assertEquals(edge.getLength(), edge.getStart().distanceTo(end), tolerance);
            }
        }
    }

    /**
     * Checks that clipped cells tile a box: areas add up to the area of the box and random points of the box belong
     * to exactly one polygon.
     *
     * @param diagram diagram to be checked.
     * @param box     box.
     * @return clipped cells.
     */
    private static List<Polygon2D> assertTilesBox(final VoronoiDiagram2D diagram, final Box2D box) {
        final var polygons = diagram.getClippedCells(box);
        final var lo = box.getLo();
        final var hi = box.getHi();
        final var width = hi.getInhomX() - lo.getInhomX();
        final var height = hi.getInhomY() - lo.getInhomY();

        var total = 0.0;
        for (final var polygon : polygons) {
            if (polygon != null) {
                total += area(polygon);
            }
        }
        assertEquals(width * height, total, RELATIVE_ERROR * width * height);

        final var random = new Random(SEED + 2);
        for (var i = 0; i < NUM_QUERIES; i++) {
            final var point = new InhomogeneousPoint2D(lo.getInhomX() + random.nextDouble() * width,
                    lo.getInhomY() + random.nextDouble() * height);
            final var distinct = new HashSet<Polygon2D>();
            for (final var polygon : polygons) {
                if (polygon != null && containsStrictly(polygon, point)) {
                    distinct.add(polygon);
                }
            }
            assertEquals(1, distinct.size());
        }
        return polygons;
    }

    /**
     * Area of a polygon computed with the shoelace formula ({@link Polygon2D#getArea()} only sums
     * {@code x_i * (y_(i+1) - y_i)}, which is exact for axis aligned polygons only).
     *
     * @param polygon polygon.
     * @return area.
     */
    private static double area(final Polygon2D polygon) {
        final var vertices = polygon.getVertices();
        var sum = 0.0;
        for (var i = 0; i < vertices.size(); i++) {
            final var p = vertices.get(i);
            final var q = vertices.get((i + 1) % vertices.size());
            sum += p.getInhomX() * q.getInhomY() - q.getInhomX() * p.getInhomY();
        }
        return 0.5 * sum;
    }

    /**
     * Checks whether a point is strictly inside a convex counter-clockwise polygon.
     *
     * @param polygon convex polygon.
     * @param point   point.
     * @return true if the point is strictly inside.
     */
    private static boolean containsStrictly(final Polygon2D polygon, final Point2D point) {
        final var vertices = polygon.getVertices();
        final var n = vertices.size();
        for (var i = 0; i < n; i++) {
            final var a = vertices.get(i);
            final var b = vertices.get((i + 1) % n);
            final var cross = (b.getInhomX() - a.getInhomX()) * (point.getInhomY() - a.getInhomY())
                    - (b.getInhomY() - a.getInhomY()) * (point.getInhomX() - a.getInhomX());
            if (cross <= 0.0) {
                return false;
            }
        }
        return true;
    }

    /**
     * Computes the indices of the vertices of the convex hull of sites in general position (Andrew's monotone
     * chain).
     *
     * @param sites sites.
     * @return indices of the hull vertices.
     */
    private static Set<Integer> convexHull(final List<Point2D> sites) {
        final var order = new ArrayList<Integer>();
        for (var i = 0; i < sites.size(); i++) {
            order.add(i);
        }
        order.sort(Comparator.<Integer>comparingDouble(i -> sites.get(i).getInhomX())
                .thenComparingDouble(i -> sites.get(i).getInhomY()));

        final var hull = new ArrayList<Integer>();
        for (var pass = 0; pass < 2; pass++) {
            final var start = hull.size();
            for (final var index : order) {
                while (hull.size() >= start + 2 && turn(sites, hull.get(hull.size() - 2), hull.getLast(), index)
                        <= 0.0) {
                    hull.removeLast();
                }
                hull.add(index);
            }
            hull.removeLast();
            Collections.reverse(order);
        }
        return new HashSet<>(hull);
    }

    /**
     * Cross product of the turn a-b-c.
     *
     * @param sites sites.
     * @param a     index of first point.
     * @param b     index of second point.
     * @param c     index of third point.
     * @return positive if the turn is counter-clockwise.
     */
    private static double turn(final List<Point2D> sites, final int a, final int b, final int c) {
        final var pa = sites.get(a);
        final var pb = sites.get(b);
        final var pc = sites.get(c);
        return (pb.getInhomX() - pa.getInhomX()) * (pc.getInhomY() - pa.getInhomY())
                - (pb.getInhomY() - pa.getInhomY()) * (pc.getInhomX() - pa.getInhomX());
    }

    /**
     * Checks that two diagrams have the same topology and that areas of bounded cells of the second one are the ones
     * of the first one multiplied by a factor.
     *
     * @param expected   reference diagram.
     * @param actual     diagram to be checked.
     * @param areaFactor expected ratio between areas.
     */
    private static void assertSameTopology(final VoronoiDiagram2D expected, final VoronoiDiagram2D actual,
                                           final double areaFactor) {
        assertEquals(expected.getVertices().size(), actual.getVertices().size());
        assertEquals(expected.getEdges().size(), actual.getEdges().size());
        for (var i = 0; i < expected.getNumSites(); i++) {
            final var a = expected.getCell(i);
            final var b = actual.getCell(i);
            assertEquals(a.isBounded(), b.isBounded());
            assertEquals(new HashSet<>(a.getNeighbors()), new HashSet<>(b.getNeighbors()));
            assertEquals(a.getVertexIndices().size(), b.getVertexIndices().size());
            if (a.isBounded()) {
                assertEquals(a.getArea() * areaFactor, b.getArea(), RELATIVE_ERROR * (1.0 + b.getArea()));
            }
        }
    }
}
