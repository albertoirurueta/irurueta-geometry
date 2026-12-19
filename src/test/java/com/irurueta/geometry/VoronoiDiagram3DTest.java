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
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiDiagram3D}.
 */
class VoronoiDiagram3DTest {

    /**
     * Absolute error tolerated in the tests.
     */
    /**
     * Minimum excess distance of a site, over the nearest one, for a query to be required outside its cell.
     */
    private static final double PARTITION_MARGIN = 1e-3;

    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Relative error tolerated when comparing distances and volumes.
     */
    private static final double RELATIVE_ERROR = 1e-8;

    /**
     * Size of the volume where random sites are generated.
     */
    private static final double VOLUME_SIZE = 100.0;

    /**
     * Number of random sites used by most tests.
     */
    private static final int NUM_SITES = 40;

    /**
     * Number of random queries used by the tests.
     */
    private static final int NUM_QUERIES = 300;

    /**
     * Seed of the random generator.
     */
    private static final long SEED = 20260707L;

    /**
     * Side of the cubic grid used by the tests (number of sites per side).
     */
    private static final int GRID_SIDE = 3;

    /**
     * Number of sites of the cube with a centre site.
     */
    private static final int CUBE_SITES = 9;

    /**
     * Checks that all Voronoi vertices are equidistant to at least 4 sites and no site is closer.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVertices_whenRandomSites_areEquidistantToFourSitesAndNoSiteIsCloser() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        assertFalse(diagram.isPlanar());
        assertFalse(diagram.getVertices().isEmpty());
        assertEquals(diagram.getDelaunayTetrahedra().size(), diagram.getVertices().size());
        for (final var vertex : diagram.getVertices()) {
            final var min = minDistance(sites, vertex);
            var closest = 0;
            for (final var site : sites) {
                if (site.distanceTo(vertex) <= min + RELATIVE_ERROR * (1.0 + min)) {
                    closest++;
                }
            }
            assertTrue(closest >= 4);
        }
    }

    /**
     * Checks that faces lie on the bisector plane of their sites, have no closer site and are oriented from the
     * left to the right site.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getFaces_whenRandomSites_lieOnBisectorPlanes() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        assertFalse(diagram.getFaces().isEmpty());
        var bounded = 0;
        var unbounded = 0;
        for (final var face : diagram.getFaces()) {
            final var left = sites.get(face.getLeftSite());
            final var right = sites.get(face.getRightSite());
            final var plane = face.getBisector();
            final var norm = Math.sqrt(plane.getA() * plane.getA() + plane.getB() * plane.getB()
                    + plane.getC() * plane.getC());
            for (final var vertex : face.getVertices()) {
                assertEquals(left.distanceTo(vertex), right.distanceTo(vertex),
                        RELATIVE_ERROR * (1.0 + left.distanceTo(vertex)));
                final var distance = (plane.getA() * vertex.getInhomX() + plane.getB() * vertex.getInhomY()
                        + plane.getC() * vertex.getInhomZ() + plane.getD()) / norm;
                assertEquals(0.0, distance, RELATIVE_ERROR * (1.0 + left.distanceTo(vertex)));
                assertTrue(minDistance(sites, vertex) >= left.distanceTo(vertex)
                        - RELATIVE_ERROR * (1.0 + left.distanceTo(vertex)));
            }
            if (face.isBounded()) {
                bounded++;
                assertTrue(newellNormalAlong(face, left, right) > 0.0);
            } else {
                unbounded++;
                assertNotNull(face.getStartRayDirection());
                assertNotNull(face.getEndRayDirection());
            }
        }
        assertTrue(bounded > 0);
        assertTrue(unbounded > 0);
    }

    /**
     * Checks that rays of unbounded faces point away from the convex hull, so that points along them stay
     * equidistant to the two sites of the face and no other site is closer.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getFaces_whenFaceIsUnbounded_raysStayOnTheFace() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        for (final var face : diagram.getFaces()) {
            if (face.isBounded()) {
                continue;
            }
            final var left = sites.get(face.getLeftSite());
            final var right = sites.get(face.getRightSite());
            final var vertices = face.getVertices();
            final var rays = new double[][]{face.getStartRayDirection(), face.getEndRayDirection()};
            final var anchors = List.of(vertices.getFirst(), vertices.getLast());
            for (var r = 0; r < rays.length; r++) {
                final var anchor = anchors.get(r);
                final var far = new InhomogeneousPoint3D(anchor.getInhomX() + 1e4 * rays[r][0],
                        anchor.getInhomY() + 1e4 * rays[r][1], anchor.getInhomZ() + 1e4 * rays[r][2]);
                final var dl = left.distanceTo(far);
                assertEquals(dl, right.distanceTo(far), RELATIVE_ERROR * dl);
                assertTrue(minDistance(sites, far) >= dl * (1.0 - RELATIVE_ERROR));
            }
        }
    }

    /**
     * Checks the nearest site found with the K-D tree against brute force.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenRandomQueries_matchesBruteForce() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);
        final var random = new Random(SEED + 1);

        for (var q = 0; q < NUM_QUERIES; q++) {
            final var query = randomPoint(random, 1.5 * VOLUME_SIZE);
            final var found = diagram.findNearestSiteIndex(query);

            assertEquals(minDistance(sites, query), sites.get(found).distanceTo(query), ABSOLUTE_ERROR);
            assertTrue(diagram.getCell(found).isInside(query, 1e-7));
            // the query belongs only to the cell of its nearest site
            final var min = minDistance(sites, query);
            for (var i = 0; i < sites.size(); i++) {
                if (sites.get(i).distanceTo(query) > min + PARTITION_MARGIN) {
                    assertFalse(diagram.getCell(i).isInside(query, 1e-7));
                }
            }
        }
    }

    /**
     * Checks the counts of the Voronoi complex against its Delaunay dual: one Voronoi vertex per tetrahedron, one
     * face per Delaunay edge and one cell per site, satisfying the Euler relation of the tetrahedralization of a
     * ball (sites - edges + triangles - tetrahedra = 1).
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenRandomSites_satisfiesEulerRelations() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        final var tetrahedra = diagram.getDelaunayTetrahedra();
        final var edges = new HashSet<List<Integer>>();
        final var triangles = new HashSet<List<Integer>>();
        for (final var tetrahedron : tetrahedra) {
            for (var i = 0; i < 4; i++) {
                for (var j = i + 1; j < 4; j++) {
                    edges.add(List.of(Math.min(tetrahedron[i], tetrahedron[j]),
                            Math.max(tetrahedron[i], tetrahedron[j])));
                }
                final var face = new ArrayList<Integer>(3);
                for (var k = 0; k < 4; k++) {
                    if (k != i) {
                        face.add(tetrahedron[k]);
                    }
                }
                Collections.sort(face);
                triangles.add(face);
            }
        }

        assertEquals(tetrahedra.size(), diagram.getVertices().size());
        assertEquals(edges.size(), diagram.getFaces().size());
        assertEquals(NUM_SITES, diagram.getCells().size());
        assertEquals(1, NUM_SITES - edges.size() + triangles.size() - tetrahedra.size());
    }

    /**
     * Checks that the volumes of the clipped cells add up to the volume of the box, both for a box inside the
     * sites and for a larger box.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenRandomSites_volumesAddUpToBoxVolume() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(randomSites(NUM_SITES, SEED));

        final var inner = new Box3D(new InhomogeneousPoint3D(20.0, 30.0, 10.0),
                new InhomogeneousPoint3D(70.0, 80.0, 60.0));
        final var outer = new Box3D(new InhomogeneousPoint3D(-300.0, -200.0, -250.0),
                new InhomogeneousPoint3D(400.0, 300.0, 350.0));
        assertEquals(50.0 * 50.0 * 50.0, totalVolume(diagram.getClippedCells(inner)), RELATIVE_ERROR * 125000.0);
        assertEquals(700.0 * 500.0 * 600.0, totalVolume(diagram.getClippedCells(outer)),
                RELATIVE_ERROR * 700.0 * 500.0 * 600.0);
    }

    /**
     * Checks that clipped cells contain only points nearer to their site.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenRandomSites_verticesBelongToCells() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);
        final var clipped = diagram.getClippedCells(new Box3D(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(VOLUME_SIZE, VOLUME_SIZE, VOLUME_SIZE)));

        for (var i = 0; i < sites.size(); i++) {
            if (clipped.get(i) == null) {
                continue;
            }
            for (final var face : clipped.get(i)) {
                for (final var vertex : face.getVertices()) {
                    assertEquals(minDistance(sites, vertex), sites.get(i).distanceTo(vertex), 1e-7);
                }
            }
        }
    }

    /**
     * Checks that unbounded cells are those on the convex hull and bounded cells have a positive volume and a
     * surface and contain their site.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getCells_whenRandomSites_boundedCellsHaveVolumeAndContainSite() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        var bounded = 0;
        for (var i = 0; i < sites.size(); i++) {
            final var cell = diagram.getCell(i);
            assertEquals(i, cell.getSiteIndex());
            assertTrue(cell.isInside(sites.get(i)));
            assertFalse(cell.getFaces().isEmpty());
            if (cell.isBounded()) {
                bounded++;
                assertTrue(cell.getVolume() > 0.0);
                assertTrue(cell.getSurface() > 0.0);
                assertTrue(cell.getFaces().size() >= 4);
            } else {
                assertEquals(Double.POSITIVE_INFINITY, cell.getVolume());
            }
            for (var f = 0; f < cell.getFaces().size(); f++) {
                final var face = cell.getFaces().get(f);
                assertSame(diagram.getFaces().get(cell.getFaceIndices().get(f)), face);
                final var neighbor = face.getLeftSite() == i ? face.getRightSite() : face.getLeftSite();
                assertEquals(neighbor, cell.getNeighbors().get(f));
            }
        }
        assertTrue(bounded > 0);
        assertTrue(bounded < sites.size());
    }

    /**
     * Checks that the bounded cell volumes are consistent with the clipped volumes when the box contains them.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVolume_whenBoxContainsBoundedCell_matchesClippedVolume() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(randomSites(NUM_SITES, SEED));
        final var clipped = diagram.getClippedCells(new Box3D(new InhomogeneousPoint3D(-1e4, -1e4, -1e4),
                new InhomogeneousPoint3D(1e4, 1e4, 1e4)));

        for (var i = 0; i < diagram.getNumSites(); i++) {
            final var cell = diagram.getCell(i);
            if (cell.isBounded()) {
                assertEquals(cell.getVolume(), volume(clipped.get(i)), RELATIVE_ERROR * cell.getVolume());
            }
        }
    }

    /**
     * Checks that the centre cell of the corners of a cube plus its centre is an octahedron.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getCell_whenCubeCornersAndCentre_centreCellIsOctahedron() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(cubeWithCentre());

        final var cell = diagram.getCell(CUBE_SITES - 1);

        assertTrue(cell.isBounded());
        assertEquals(8, cell.getFaces().size());
        assertEquals(6, cell.getVertices().size());
        assertEquals(4.0 / 3.0 * 0.75 * 0.75 * 0.75, cell.getVolume(), ABSOLUTE_ERROR);
        assertEquals(2.0 * Math.sqrt(3.0) * 2.0 * 0.75 * 0.75, cell.getSurface(), ABSOLUTE_ERROR);
        for (var i = 0; i < CUBE_SITES - 1; i++) {
            assertFalse(diagram.getCell(i).isBounded());
        }
        for (final var face : cell.getFaces()) {
            assertEquals(3, face.getVertexIndices().size());
        }
    }

    /**
     * Checks that clipped cells of a cube with a centre tile the box.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenCubeCornersAndCentre_volumesAddUpToBoxVolume() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(cubeWithCentre());

        final var box = new Box3D(new InhomogeneousPoint3D(-1.0, -1.0, -1.0), new InhomogeneousPoint3D(2.0, 2.0, 2.0));

        assertEquals(27.0, totalVolume(diagram.getClippedCells(box)), RELATIVE_ERROR * 27.0);
    }

    /**
     * Checks the cells of a cubic grid, whose sites are cospherical.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getCells_whenCubicGrid_interiorCellIsCubeAndOthersAreUnbounded() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(gridSites());

        assertFalse(diagram.isPlanar());
        for (var i = 0; i < diagram.getNumSites(); i++) {
            final var cell = diagram.getCell(i);
            if (i == 13) {
                assertTrue(cell.isBounded());
                assertEquals(1.0, cell.getVolume(), ABSOLUTE_ERROR);
                assertEquals(6, cell.getFaces().size());
                assertEquals(6, cell.getNeighbors().size());
            } else {
                assertFalse(cell.isBounded());
            }
        }
        // only the vertices of the interior cube exist: all 8 corners of the central cell
        assertEquals(8, diagram.getVertices().size());
        final var box = new Box3D(new InhomogeneousPoint3D(-2.0, -2.0, -2.0), new InhomogeneousPoint3D(4.0, 5.0, 3.0));
        assertEquals(6.0 * 7.0 * 5.0, totalVolume(diagram.getClippedCells(box)), RELATIVE_ERROR * 210.0);
    }

    /**
     * Checks that coplanar sites produce a planar diagram of infinite prisms matching the 2D diagram.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreCoplanar_buildsExtrudedDiagram() throws VoronoiException {
        final var random = new Random(SEED);
        final var sites3D = new ArrayList<Point3D>();
        final var sites2D = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_SITES; i++) {
            final var x = random.nextDouble() * VOLUME_SIZE;
            final var y = random.nextDouble() * VOLUME_SIZE;
            sites3D.add(new InhomogeneousPoint3D(x, y, 5.0));
            sites2D.add(new InhomogeneousPoint2D(x, y));
        }
        final var diagram = new VoronoiDiagram3D(sites3D);
        final var diagram2D = new VoronoiDiagram2D(sites2D);

        assertTrue(diagram.isPlanar());
        assertTrue(diagram.getDelaunayTetrahedra().isEmpty());
        assertEquals(diagram2D.getVertices().size(), diagram.getVertices().size());
        assertEquals(diagram2D.getEdges().size(), diagram.getFaces().size());
        for (final var face : diagram.getFaces()) {
            assertFalse(face.isBounded());
            final var extrusion = face.getExtrusionDirection();
            assertNotNull(extrusion);
            assertEquals(1.0, Math.abs(extrusion[2]), ABSOLUTE_ERROR);
        }
        for (var i = 0; i < NUM_SITES; i++) {
            final var cell = diagram.getCell(i);
            final var cell2D = diagram2D.getCell(i);
            assertFalse(cell.isBounded());
            assertEquals(Double.POSITIVE_INFINITY, cell.getVolume());
            assertEquals(Double.POSITIVE_INFINITY, cell.getSurface());
            assertEquals(sortedNeighbors(cell2D.getNeighbors()), sortedNeighbors(cell.getNeighbors()));
            assertEquals(cell2D.getVertices().size(), cell.getVertices().size());
        }
        final var query = new Random(SEED + 2);
        for (var q = 0; q < NUM_QUERIES; q++) {
            final var x = query.nextDouble() * VOLUME_SIZE;
            final var y = query.nextDouble() * VOLUME_SIZE;
            final var z = (query.nextDouble() - 0.5) * 1000.0;
            assertEquals(diagram2D.findNearestSiteIndex(new InhomogeneousPoint2D(x, y)),
                    diagram.findNearestSiteIndex(new InhomogeneousPoint3D(x, y, z)));
        }
        final var box = new Box3D(new InhomogeneousPoint3D(-10.0, -10.0, -3.0),
                new InhomogeneousPoint3D(120.0, 110.0, 12.0));
        assertEquals(130.0 * 120.0 * 15.0, totalVolume(diagram.getClippedCells(box)), RELATIVE_ERROR * 234000.0);
    }

    /**
     * Checks that the vertices of a planar diagram lie on the plane of the sites.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVertices_whenSitesAreCoplanar_lieOnThePlane() throws VoronoiException {
        final var sites = new ArrayList<Point3D>();
        final var random = new Random(SEED);
        for (var i = 0; i < 20; i++) {
            final var x = random.nextDouble() * VOLUME_SIZE;
            final var y = random.nextDouble() * VOLUME_SIZE;
            // plane x + 2y - z = 3
            sites.add(new InhomogeneousPoint3D(x, y, x + 2.0 * y - 3.0));
        }
        final var diagram = new VoronoiDiagram3D(sites);

        assertTrue(diagram.isPlanar());
        for (final var vertex : diagram.getVertices()) {
            assertEquals(3.0, vertex.getInhomX() + 2.0 * vertex.getInhomY() - vertex.getInhomZ(),
                    RELATIVE_ERROR * VOLUME_SIZE);
        }
    }

    /**
     * Checks that two sites produce a single face being a full plane.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenTwoSites_buildsTwoHalfSpaces() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(2.0, 0.0, 0.0)));

        assertTrue(diagram.isPlanar());
        assertTrue(diagram.getVertices().isEmpty());
        assertEquals(1, diagram.getFaces().size());
        final var face = diagram.getFaces().getFirst();
        assertNotNull(face.getStartRayDirection());
        assertNotNull(face.getEndRayDirection());
        assertNotNull(face.getExtrusionDirection());
        assertEquals(2, diagram.getCells().size());
        assertEquals(0, diagram.findNearestSiteIndex(new InhomogeneousPoint3D(0.9, 5.0, -3.0)));
        assertEquals(1, diagram.findNearestSiteIndex(new InhomogeneousPoint3D(1.1, 5.0, -3.0)));
        final var box = new Box3D(new InhomogeneousPoint3D(-1.0, -1.0, -1.0), new InhomogeneousPoint3D(3.0, 1.0, 1.0));
        final var clipped = diagram.getClippedCells(box);
        assertEquals(2.0 * 2.0 * 2.0, volume(clipped.get(0)), ABSOLUTE_ERROR);
        assertEquals(2.0 * 2.0 * 2.0, volume(clipped.get(1)), ABSOLUTE_ERROR);
    }

    /**
     * Checks that colinear sites produce a planar diagram whose cells are slabs.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreColinear_buildsSlabs() throws VoronoiException {
        final var sites = new ArrayList<Point3D>();
        for (var i = 0; i < 5; i++) {
            sites.add(new InhomogeneousPoint3D(i, 2.0 * i, -i));
        }
        final var diagram = new VoronoiDiagram3D(sites);

        assertTrue(diagram.isPlanar());
        assertEquals(4, diagram.getFaces().size());
        assertEquals(2, diagram.getCell(2).getNeighbors().size());
        final var box = new Box3D(new InhomogeneousPoint3D(-5.0, -5.0, -5.0), new InhomogeneousPoint3D(5.0, 5.0, 5.0));
        assertEquals(1000.0, totalVolume(diagram.getClippedCells(box)), RELATIVE_ERROR * 1000.0);
    }

    /**
     * Checks that three non-colinear sites produce a planar diagram.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenThreeSites_isPlanar() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(List.of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(2.0, 0.0, 1.0), new InhomogeneousPoint3D(0.0, 3.0, 1.0)));

        assertTrue(diagram.isPlanar());
        assertEquals(1, diagram.getVertices().size());
        assertEquals(3, diagram.getFaces().size());
        final var vertex = diagram.getVertices().getFirst();
        final var distance = diagram.getSites().getFirst().distanceTo(vertex);
        assertEquals(distance, diagram.getSites().get(1).distanceTo(vertex), ABSOLUTE_ERROR);
        assertEquals(distance, diagram.getSites().get(2).distanceTo(vertex), ABSOLUTE_ERROR);
    }

    /**
     * Checks that duplicated sites share the cell of their first occurrence and the diagram equals the one without
     * duplicates.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenDuplicatedSites_shareCellOfFirstOccurrence() throws VoronoiException {
        final var sites = randomSites(20, SEED);
        final var withDuplicates = new ArrayList<>(sites);
        withDuplicates.add(new InhomogeneousPoint3D(sites.get(3)));
        withDuplicates.add(new InhomogeneousPoint3D(sites.get(7)));

        final var diagram = new VoronoiDiagram3D(withDuplicates);
        final var reference = new VoronoiDiagram3D(sites);

        assertEquals(22, diagram.getNumSites());
        assertEquals(20, diagram.getNumDistinctSites());
        assertSame(diagram.getCell(3), diagram.getCell(20));
        assertSame(diagram.getCell(7), diagram.getCell(21));
        assertEquals(3, diagram.getCell(20).getSiteIndex());
        assertEquals(reference.getFaces().size(), diagram.getFaces().size());
        assertEquals(reference.getVertices().size(), diagram.getVertices().size());
        assertEquals(3, diagram.findNearestSiteIndex(new InhomogeneousPoint3D(sites.get(3))));
        final var clipped = diagram.getClippedCells(new Box3D(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(VOLUME_SIZE, VOLUME_SIZE, VOLUME_SIZE)));
        assertSame(clipped.get(3), clipped.get(20));
        assertSame(clipped.get(7), clipped.get(21));
    }

    /**
     * Checks that a null list of sites is rejected.
     */
    @Test
    void constructor_whenSitesAreNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagram3D(null));
    }

    /**
     * Checks that a null site is rejected.
     */
    @Test
    void constructor_whenSiteIsNull_throwsIllegalArgumentException() {
        final var sites = new ArrayList<Point3D>();
        sites.add(new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        sites.add(null);

        assertThrows(IllegalArgumentException.class, () -> new VoronoiDiagram3D(sites));
    }

    /**
     * Checks that sites at infinity are rejected.
     */
    @Test
    void constructor_whenSiteIsAtInfinity_throwsVoronoiException() {
        final var sites = List.<Point3D>of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0), new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(sites));
    }

    /**
     * Checks that sites with non-finite coordinates are rejected.
     */
    @Test
    void constructor_whenSiteIsNotFinite_throwsVoronoiException() {
        final var withNaN = List.<Point3D>of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(Double.NaN, 0.0, 0.0));
        final var withInfinite = List.<Point3D>of(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(0.0, Double.POSITIVE_INFINITY, 0.0));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(withNaN));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(withInfinite));
    }

    /**
     * Checks that less than two distinct sites are rejected.
     */
    @Test
    void constructor_whenLessThanTwoDistinctSites_throwsVoronoiException() {
        final var empty = List.<Point3D>of();
        final var single = List.<Point3D>of(new InhomogeneousPoint3D(1.0, 2.0, 3.0));
        final var repeated = List.<Point3D>of(new InhomogeneousPoint3D(1.0, 2.0, 3.0),
                new InhomogeneousPoint3D(1.0, 2.0, 3.0), new InhomogeneousPoint3D(1.0, 2.0, 3.0));

        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(empty));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(single));
        assertThrows(VoronoiException.class, () -> new VoronoiDiagram3D(repeated));
    }

    /**
     * Checks invalid arguments of the nearest site search.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void findNearestSiteIndex_whenPointIsInvalid_throwsIllegalArgumentException() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(randomSites(NUM_SITES, SEED));
        final var infinity = new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(null));
        assertThrows(IllegalArgumentException.class, () -> diagram.findNearestSiteIndex(infinity));
    }

    /**
     * Checks that clipping with a null box is rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenBoxIsNull_throwsIllegalArgumentException() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(randomSites(NUM_SITES, SEED));

        assertThrows(IllegalArgumentException.class, () -> diagram.getClippedCells(null));
    }

    /**
     * Checks that a box far from the sites still yields polyhedra for the cells reaching it and null for the
     * others, adding up to the volume of the box.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getClippedCells_whenBoxIsFarFromSites_hasNullCellsAndVolumesAddUp() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(randomSites(NUM_SITES, SEED));
        final var box = new Box3D(new InhomogeneousPoint3D(1e3, 1e3, 1e3), new InhomogeneousPoint3D(1.1e3, 1.2e3, 1.3e3));

        final var clipped = diagram.getClippedCells(box);

        assertTrue(clipped.stream().anyMatch(Objects::isNull));
        assertEquals(100.0 * 200.0 * 300.0, totalVolume(clipped), RELATIVE_ERROR * 6e6);
    }

    /**
     * Checks that the returned collections are copies where mutable.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getSites_whenModified_doesNotAffectDiagram() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var diagram = new VoronoiDiagram3D(sites);

        diagram.getSites().getFirst().setInhomogeneousCoordinates(-1.0, -1.0, -1.0);
        diagram.getVertices().getFirst().setInhomogeneousCoordinates(-1.0, -1.0, -1.0);
        diagram.getDelaunayTetrahedra().getFirst()[0] = -5;

        assertEquals(0.0, sites.getFirst().distanceTo(diagram.getSites().getFirst()), ABSOLUTE_ERROR);
        assertNotSame(diagram.getSites().getFirst(), diagram.getSites().getFirst());
        assertTrue(diagram.getDelaunayTetrahedra().getFirst()[0] >= 0);
        assertEquals(NUM_SITES, diagram.getNumSites());
    }

    /**
     * Checks that translating, rotating and scaling the sites preserves the structure of the diagram.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenSitesAreMovedAndScaled_preservesStructure() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);
        final var scale = 3.0;
        final var transformed = new ArrayList<Point3D>();
        for (final var site : sites) {
            // rotation of 40 degrees around the axis (1, 2, 2) / 3 (Rodrigues formula), scaling and translation
            final var rotated = rotate(site, new double[]{1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0}, Math.toRadians(40.0));
            transformed.add(new InhomogeneousPoint3D(scale * rotated[0] + 10.0, scale * rotated[1] - 20.0,
                    scale * rotated[2] + 30.0));
        }

        final var original = new VoronoiDiagram3D(sites);
        final var moved = new VoronoiDiagram3D(transformed);

        assertEquals(original.getVertices().size(), moved.getVertices().size());
        assertEquals(original.getFaces().size(), moved.getFaces().size());
        for (var i = 0; i < NUM_SITES; i++) {
            final var a = original.getCell(i);
            final var b = moved.getCell(i);
            assertEquals(a.isBounded(), b.isBounded());
            assertEquals(sortedNeighbors(a.getNeighbors()), sortedNeighbors(b.getNeighbors()));
            if (a.isBounded()) {
                assertEquals(scale * scale * scale * a.getVolume(), b.getVolume(),
                        RELATIVE_ERROR * b.getVolume());
                assertEquals(scale * scale * a.getSurface(), b.getSurface(), RELATIVE_ERROR * b.getSurface());
            }
        }
    }

    /**
     * Checks that building the diagram twice gives identical results.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void constructor_whenBuiltTwice_isDeterministic() throws VoronoiException {
        final var sites = randomSites(NUM_SITES, SEED);

        final var first = new VoronoiDiagram3D(sites);
        final var second = new VoronoiDiagram3D(sites);

        assertEquals(first.getVertices().size(), second.getVertices().size());
        for (var i = 0; i < first.getVertices().size(); i++) {
            assertEquals(0.0, first.getVertices().get(i).distanceTo(second.getVertices().get(i)), 0.0);
        }
        assertEquals(first.getFaces().size(), second.getFaces().size());
        for (var i = 0; i < first.getFaces().size(); i++) {
            assertEquals(first.getFaces().get(i).getVertexIndices(), second.getFaces().get(i).getVertexIndices());
            assertEquals(first.getFaces().get(i).getLeftSite(), second.getFaces().get(i).getLeftSite());
            assertEquals(first.getFaces().get(i).getRightSite(), second.getFaces().get(i).getRightSite());
        }
        for (var i = 0; i < first.getDelaunayTetrahedra().size(); i++) {
            assertArrayEquals(first.getDelaunayTetrahedra().get(i), second.getDelaunayTetrahedra().get(i));
        }
    }

    /**
     * Checks that nearly coplanar sites (the points of the issue) give a diagram built from their tetrahedralization,
     * not a planar one, down to 1e-12.
     *
     * @throws VoronoiException if the diagram cannot be built.
     */
    @Test
    void constructor_whenNearlyCoplanarSitesOfIssue_buildsNonPlanarDiagram() throws VoronoiException {
        for (var exponent = 1; exponent <= 12; exponent++) {
            final var h = Math.pow(10.0, -exponent);
            final var sites = List.<Point3D>of(new InhomogeneousPoint3D(0, 0, 0),
                    new InhomogeneousPoint3D(1, 0, h), new InhomogeneousPoint3D(1, 1, 0),
                    new InhomogeneousPoint3D(0, 1, h), new InhomogeneousPoint3D(0.5, 0.4, h / 2.0));

            final var diagram = new VoronoiDiagram3D(sites);

            assertFalse(diagram.isPlanar(), "planar for h = " + h);
            assertEquals(5, diagram.getNumSites());
            assertEquals(5, diagram.getCells().size());
            assertFalse(diagram.getDelaunayTetrahedra().isEmpty(), "no tetrahedra for h = " + h);
        }
    }

    /**
     * Generates random sites inside a cube.
     *
     * @param count number of sites.
     * @param seed  seed of the random generator.
     * @return sites.
     */
    private static List<Point3D> randomSites(final int count, final long seed) {
        final var random = new Random(seed);
        final var result = new ArrayList<Point3D>(count);
        for (var i = 0; i < count; i++) {
            result.add(randomPoint(random, VOLUME_SIZE));
        }
        return result;
    }

    /**
     * Generates a random point in the cube [-size / 4, size] on each axis.
     *
     * @param random random generator.
     * @param size   size of the cube.
     * @return point.
     */
    private static Point3D randomPoint(final Random random, final double size) {
        return new InhomogeneousPoint3D(random.nextDouble() * size - 0.25 * size, random.nextDouble() * size,
                random.nextDouble() * size);
    }

    /**
     * Builds the 8 corners of the unit cube and its centre (last site).
     *
     * @return sites.
     */
    private static List<Point3D> cubeWithCentre() {
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < 2; i++) {
            for (var j = 0; j < 2; j++) {
                for (var k = 0; k < 2; k++) {
                    result.add(new InhomogeneousPoint3D(i, j, k));
                }
            }
        }
        result.add(new InhomogeneousPoint3D(0.5, 0.5, 0.5));
        return result;
    }

    /**
     * Builds the sites of a cubic grid with unit spacing.
     *
     * @return sites, the one in the middle having index 13.
     */
    private static List<Point3D> gridSites() {
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < GRID_SIDE; i++) {
            for (var j = 0; j < GRID_SIDE; j++) {
                for (var k = 0; k < GRID_SIDE; k++) {
                    result.add(new InhomogeneousPoint3D(i, j, k));
                }
            }
        }
        return result;
    }

    /**
     * Computes the distance from a point to the closest site.
     *
     * @param sites sites.
     * @param point point.
     * @return minimum distance.
     */
    private static double minDistance(final List<Point3D> sites, final Point3D point) {
        var min = Double.POSITIVE_INFINITY;
        for (final var site : sites) {
            min = Math.min(min, site.distanceTo(point));
        }
        return min;
    }

    /**
     * Computes the component of the Newell normal of a face along the direction going from its left to its right
     * site.
     *
     * @param face  face.
     * @param left  left site.
     * @param right right site.
     * @return dot product of the (unnormalized) Newell normal with the direction between sites.
     */
    private static double newellNormalAlong(final VoronoiFace3D face, final Point3D left, final Point3D right) {
        final var vertices = face.getVertices();
        var nx = 0.0;
        var ny = 0.0;
        var nz = 0.0;
        final var origin = vertices.getFirst();
        for (var i = 1; i < vertices.size() - 1; i++) {
            final var p = vertices.get(i);
            final var q = vertices.get(i + 1);
            final var ax = p.getInhomX() - origin.getInhomX();
            final var ay = p.getInhomY() - origin.getInhomY();
            final var az = p.getInhomZ() - origin.getInhomZ();
            final var bx = q.getInhomX() - origin.getInhomX();
            final var by = q.getInhomY() - origin.getInhomY();
            final var bz = q.getInhomZ() - origin.getInhomZ();
            nx += ay * bz - az * by;
            ny += az * bx - ax * bz;
            nz += ax * by - ay * bx;
        }
        return nx * (right.getInhomX() - left.getInhomX()) + ny * (right.getInhomY() - left.getInhomY())
                + nz * (right.getInhomZ() - left.getInhomZ());
    }

    /**
     * Sums the volume of all the clipped cells.
     *
     * @param clipped clipped cells, possibly containing null elements.
     * @return total volume.
     */
    private static double totalVolume(final List<List<Polygon3D>> clipped) {
        var sum = 0.0;
        for (final var polyhedron : clipped) {
            if (polyhedron != null) {
                sum += volume(polyhedron);
            }
        }
        return sum;
    }

    /**
     * Computes the volume of a convex polyhedron whose faces are counter-clockwise when seen from outside.
     *
     * @param polyhedron faces of the polyhedron.
     * @return volume.
     */
    private static double volume(final List<Polygon3D> polyhedron) {
        final var origin = polyhedron.getFirst().getVertices().getFirst();
        var sum = 0.0;
        for (final var face : polyhedron) {
            final var vertices = face.getVertices();
            final var a = vertices.getFirst();
            for (var i = 1; i < vertices.size() - 1; i++) {
                final var b = vertices.get(i);
                final var c = vertices.get(i + 1);
                final var ax = a.getInhomX() - origin.getInhomX();
                final var ay = a.getInhomY() - origin.getInhomY();
                final var az = a.getInhomZ() - origin.getInhomZ();
                final var bx = b.getInhomX() - origin.getInhomX();
                final var by = b.getInhomY() - origin.getInhomY();
                final var bz = b.getInhomZ() - origin.getInhomZ();
                final var cx = c.getInhomX() - origin.getInhomX();
                final var cy = c.getInhomY() - origin.getInhomY();
                final var cz = c.getInhomZ() - origin.getInhomZ();
                sum += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
            }
        }
        return sum / 6.0;
    }

    /**
     * Rotates a point around an axis through the origin.
     *
     * @param point point to be rotated.
     * @param axis  unit axis.
     * @param angle angle in radians.
     * @return rotated coordinates.
     */
    private static double[] rotate(final Point3D point, final double[] axis, final double angle) {
        final var p = new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        final var dot = axis[0] * p[0] + axis[1] * p[1] + axis[2] * p[2];
        final var cross = new double[]{axis[1] * p[2] - axis[2] * p[1], axis[2] * p[0] - axis[0] * p[2],
                axis[0] * p[1] - axis[1] * p[0]};
        final var result = new double[3];
        for (var i = 0; i < 3; i++) {
            result[i] = p[i] * cos + cross[i] * sin + axis[i] * dot * (1.0 - cos);
        }
        return result;
    }

    /**
     * Sorts neighbour indices.
     *
     * @param neighbors neighbour indices.
     * @return sorted copy of the neighbour indices.
     */
    private static List<Integer> sortedNeighbors(final List<Integer> neighbors) {
        final var result = new ArrayList<>(neighbors);
        Collections.sort(result);
        return result;
    }
}
