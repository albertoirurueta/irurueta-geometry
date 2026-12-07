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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiCell3D}.
 */
class VoronoiCell3DTest {

    /**
     * Absolute error tolerated in the tests.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Side of the grid used by the tests (number of sites per side).
     */
    private static final int GRID_SIDE = 3;

    /**
     * Number of faces of a cube.
     */
    private static final int CUBE_FACES = 6;

    /**
     * Checks the volume, surface and faces of the bounded cubic cell in the middle of a cubic grid.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVolume_whenCellIsCubeOfGrid_returnsOne() throws VoronoiException {
        final var cell = gridCell();

        assertTrue(cell.isBounded());
        assertEquals(1.0, cell.getVolume(), ABSOLUTE_ERROR);
        assertEquals(CUBE_FACES, cell.getSurface(), ABSOLUTE_ERROR);
        assertEquals(CUBE_FACES, cell.getFaces().size());
        assertEquals(CUBE_FACES, cell.getFaceIndices().size());
        assertEquals(CUBE_FACES, cell.getNeighbors().size());
        assertEquals(8, cell.getVertices().size());
        assertEquals(8, cell.getVertexIndices().size());
    }

    /**
     * Checks that unbounded cells have neither volume nor surface available.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getVolume_whenCellIsUnbounded_returnsInfinity() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(gridSites());
        final var cell = diagram.getCell(0);

        assertFalse(cell.isBounded());
        assertEquals(Double.POSITIVE_INFINITY, cell.getVolume());
        assertEquals(Double.POSITIVE_INFINITY, cell.getSurface());
    }

    /**
     * Checks that the site and the vertices are returned as copies.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void getSite_whenModified_doesNotAffectCell() throws VoronoiException {
        final var cell = gridCell();
        final var expected = new InhomogeneousPoint3D(1.0, 1.0, 1.0);

        final var site = cell.getSite();
        site.setInhomogeneousCoordinates(7.0, 7.0, 7.0);
        cell.getVertices().getFirst().setInhomogeneousCoordinates(7.0, 7.0, 7.0);

        assertEquals(0.0, expected.distanceTo(cell.getSite()), ABSOLUTE_ERROR);
        assertNotSame(cell.getSite(), cell.getSite());
        assertEquals(13, cell.getSiteIndex());
        assertTrue(expected.distanceTo(cell.getVertices().getFirst()) < 1.0);
    }

    /**
     * Checks that points of the cell are inside it and other points are not.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void isInside_whenPointsInsideAndOutside_returnsExpectedResult() throws VoronoiException {
        final var cell = gridCell();

        assertTrue(cell.isInside(new InhomogeneousPoint3D(1.0, 1.0, 1.0)));
        assertTrue(cell.isInside(new InhomogeneousPoint3D(1.4, 0.6, 1.2)));
        assertTrue(cell.isInside(new InhomogeneousPoint3D(1.5, 1.5, 1.5)));
        assertFalse(cell.isInside(new InhomogeneousPoint3D(1.6, 1.0, 1.0)));
        assertTrue(cell.isInside(new InhomogeneousPoint3D(1.6, 1.0, 1.0), 0.2));
    }

    /**
     * Checks that a negative threshold is rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void isInside_whenThresholdIsNegative_throwsIllegalArgumentException() throws VoronoiException {
        final var cell = gridCell();
        final var point = new InhomogeneousPoint3D(1.0, 1.0, 1.0);

        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point, -1.0));
    }

    /**
     * Checks that a point at infinity is rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void isInside_whenPointIsAtInfinity_throwsIllegalArgumentException() throws VoronoiException {
        final var cell = gridCell();
        final var point = new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point));
    }

    /**
     * Checks that clipping a cell with a box inside it returns the box.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoxIsInsideCell_returnsBox() throws VoronoiException {
        final var cell = gridCell();

        final var polyhedron = cell.clip(new Box3D(new InhomogeneousPoint3D(0.8, 0.8, 0.8),
                new InhomogeneousPoint3D(1.2, 1.2, 1.2)));

        assertNotNull(polyhedron);
        assertEquals(CUBE_FACES, polyhedron.size());
        assertEquals(0.4 * 0.4 * 0.4, volume(polyhedron), ABSOLUTE_ERROR);
    }

    /**
     * Checks that clipping a cell with a box containing it returns the cell.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoxContainsCell_returnsCell() throws VoronoiException {
        final var cell = gridCell();

        final var polyhedron = cell.clip(new Box3D(new InhomogeneousPoint3D(-5.0, -5.0, -5.0),
                new InhomogeneousPoint3D(5.0, 5.0, 5.0)));

        assertNotNull(polyhedron);
        assertEquals(CUBE_FACES, polyhedron.size());
        assertEquals(cell.getVolume(), volume(polyhedron), ABSOLUTE_ERROR);
    }

    /**
     * Checks that clipping an unbounded cell returns a finite polyhedron.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenCellIsUnbounded_returnsFinitePolyhedron() throws VoronoiException {
        final var diagram = new VoronoiDiagram3D(gridSites());

        // corner cell of the grid: [-inf, 0.5]^3 clipped with [-1, 2]^3
        final var polyhedron = diagram.getCell(0).clip(new Box3D(new InhomogeneousPoint3D(-1.0, -1.0, -1.0),
                new InhomogeneousPoint3D(2.0, 2.0, 2.0)));

        assertNotNull(polyhedron);
        assertEquals(1.5 * 1.5 * 1.5, volume(polyhedron), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a box not intersecting the cell, or only touching it, returns null.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoxDoesNotOverlapCell_returnsNull() throws VoronoiException {
        final var cell = gridCell();

        assertNull(cell.clip(new Box3D(new InhomogeneousPoint3D(5.0, 5.0, 5.0),
                new InhomogeneousPoint3D(6.0, 6.0, 6.0))));
        assertNull(cell.clip(new Box3D(new InhomogeneousPoint3D(1.5, 0.0, 0.0),
                new InhomogeneousPoint3D(2.5, 3.0, 3.0))));
    }

    /**
     * Checks that a degenerate box returns null.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoxIsDegenerate_returnsNull() throws VoronoiException {
        final var cell = gridCell();

        assertNull(cell.clip(new Box3D(new InhomogeneousPoint3D(1.0, 1.0, 1.0),
                new InhomogeneousPoint3D(1.0, 1.0, 1.0))));
    }

    /**
     * Checks that a null box is rejected.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenBoxIsNull_throwsIllegalArgumentException() throws VoronoiException {
        final var cell = gridCell();

        assertThrows(IllegalArgumentException.class, () -> cell.clip(null));
    }

    /**
     * Checks that faces of a clipped cell are oriented outwards.
     *
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    @Test
    void clip_whenCellIsClipped_facesPointOutwards() throws VoronoiException {
        final var cell = gridCell();
        final var polyhedron = cell.clip(new Box3D(new InhomogeneousPoint3D(0.8, 0.8, 0.8),
                new InhomogeneousPoint3D(1.7, 1.2, 1.2)));

        assertNotNull(polyhedron);
        final var centre = new InhomogeneousPoint3D(1.0, 1.0, 1.0);
        for (final var face : polyhedron) {
            final var vertices = face.getVertices();
            final var a = vertices.get(0);
            final var b = vertices.get(1);
            final var c = vertices.get(2);
            final var ux = b.getInhomX() - a.getInhomX();
            final var uy = b.getInhomY() - a.getInhomY();
            final var uz = b.getInhomZ() - a.getInhomZ();
            final var vx = c.getInhomX() - a.getInhomX();
            final var vy = c.getInhomY() - a.getInhomY();
            final var vz = c.getInhomZ() - a.getInhomZ();
            final var nx = uy * vz - uz * vy;
            final var ny = uz * vx - ux * vz;
            final var nz = ux * vy - uy * vx;
            final var outside = nx * (a.getInhomX() - centre.getInhomX()) + ny * (a.getInhomY() - centre.getInhomY())
                    + nz * (a.getInhomZ() - centre.getInhomZ());
            assertTrue(outside > 0.0);
        }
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
     * Gets the cell of the site in the middle of the cubic grid.
     *
     * @return the cubic cell.
     * @throws VoronoiException if the diagram cannot be built (never happens).
     */
    private static VoronoiCell3D gridCell() throws VoronoiException {
        return new VoronoiDiagram3D(gridSites()).getCell(13);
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
}
