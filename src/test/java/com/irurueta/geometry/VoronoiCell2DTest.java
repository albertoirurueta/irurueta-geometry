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

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiCell2D}.
 */
class VoronoiCell2DTest {

    /**
     * Absolute error tolerated in the tests.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Area of the square cell used by the tests (side 2).
     */
    private static final double SQUARE_AREA = 4.0;

    /**
     * Half-side of the square cell used by the tests.
     */
    private static final double HALF_SIDE = 1.0;

    /**
     * Site index used by the tests.
     */
    private static final int SITE_INDEX = 4;

    /**
     * Checks the accessors of a bounded cell.
     */
    @Test
    void constructor_whenBoundedCell_exposesItsData() {
        final var cell = createSquareCell();

        assertEquals(SITE_INDEX, cell.getSiteIndex());
        assertEquals(0.0, cell.getSite().getInhomX(), ABSOLUTE_ERROR);
        assertTrue(cell.isBounded());
        assertEquals(List.of(0, 1, 2, 3), cell.getVertexIndices());
        assertEquals(4, cell.getVertices().size());
        assertEquals(List.of(10, 11, 12, 13), cell.getEdgeIndices());
        assertEquals(List.of(0, 1, 2, 3), cell.getNeighbors());
    }

    /**
     * Checks that returned lists of indices cannot be modified.
     */
    @Test
    void getNeighbors_whenModified_throwsUnsupportedOperationException() {
        final var cell = createSquareCell();
        final var neighbors = cell.getNeighbors();

        assertThrows(UnsupportedOperationException.class, () -> neighbors.add(0));
    }

    /**
     * Checks that returned points are copies.
     */
    @Test
    void getVertices_whenReturnedPointIsModified_doesNotModifyCell() {
        final var cell = createSquareCell();

        cell.getVertices().get(0).setInhomogeneousCoordinates(10.0, 10.0);
        cell.getSite().setInhomogeneousCoordinates(10.0, 10.0);

        assertEquals(-HALF_SIDE, cell.getVertices().get(0).getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, cell.getSite().getInhomX(), ABSOLUTE_ERROR);
    }

    /**
     * Checks the area of a bounded cell.
     */
    @Test
    void getArea_whenBoundedCell_returnsPolygonArea() {
        assertEquals(SQUARE_AREA, createSquareCell().getArea(), ABSOLUTE_ERROR);
    }

    /**
     * Checks the area of an unbounded cell.
     */
    @Test
    void getArea_whenUnboundedCell_returnsInfinity() {
        assertEquals(Double.POSITIVE_INFINITY, createHalfPlaneCell().getArea());
    }

    /**
     * Checks that points inside, outside and on the boundary of a bounded cell are classified.
     */
    @Test
    void isInside_whenPointsInsideOutsideAndOnBoundary_classifiesThem() {
        final var cell = createSquareCell();

        assertTrue(cell.isInside(new InhomogeneousPoint2D(0.5, 0.5)));
        assertTrue(cell.isInside(new InhomogeneousPoint2D(HALF_SIDE, 0.0)));
        assertFalse(cell.isInside(new InhomogeneousPoint2D(1.5, 0.0)));
        assertFalse(cell.isInside(new InhomogeneousPoint2D(0.0, -1.5)));
    }

    /**
     * Checks that the threshold relaxes the boundary check.
     */
    @Test
    void isInside_whenPointOutsideButWithinThreshold_returnsTrue() {
        final var cell = createSquareCell();
        final var point = new InhomogeneousPoint2D(1.05, 0.0);

        assertFalse(cell.isInside(point, 0.0));
        assertTrue(cell.isInside(point, 0.1));
    }

    /**
     * Checks that the half-plane test works for unbounded cells.
     */
    @Test
    void isInside_whenUnboundedCell_usesHalfPlanes() {
        final var cell = createHalfPlaneCell();

        assertTrue(cell.isInside(new InhomogeneousPoint2D(-100.0, 100.0)));
        assertFalse(cell.isInside(new InhomogeneousPoint2D(1.5, 0.0)));
    }

    /**
     * Checks that a negative threshold is rejected.
     */
    @Test
    void isInside_whenThresholdIsNegative_throwsIllegalArgumentException() {
        final var cell = createSquareCell();
        final var point = new InhomogeneousPoint2D();

        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point, -1.0));
    }

    /**
     * Checks that a point at infinity is rejected.
     */
    @Test
    void isInside_whenPointAtInfinity_throwsIllegalArgumentException() {
        final var cell = createSquareCell();
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> cell.isInside(point));
    }

    /**
     * Checks the conversion of a bounded cell into a polygon.
     *
     * @throws VoronoiException if the cell cannot be converted (never happens).
     */
    @Test
    void toPolygon_whenBoundedCell_returnsPolygonWithCellVertices() throws VoronoiException {
        final var polygon = createSquareCell().toPolygon();

        assertEquals(4, polygon.getVertices().size());
        assertEquals(SQUARE_AREA, polygon.getArea(), ABSOLUTE_ERROR);
        assertFalse(polygon.areVerticesClockwise());
    }

    /**
     * Checks that unbounded cells cannot be converted into polygons.
     */
    @Test
    void toPolygon_whenUnboundedCell_throwsVoronoiException() {
        final var cell = createHalfPlaneCell();

        assertThrows(VoronoiException.class, cell::toPolygon);
    }

    /**
     * Checks clipping a bounded cell with a box that overlaps a quarter of it.
     */
    @Test
    void clip_whenBoxOverlapsPartOfBoundedCell_returnsIntersection() {
        final var box = new Box2D(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(3.0, 3.0));

        final var polygon = createSquareCell().clip(box);

        assertNotNull(polygon);
        assertEquals(1.0, polygon.getArea(), ABSOLUTE_ERROR);
    }

    /**
     * Checks clipping a bounded cell with a box that contains it.
     */
    @Test
    void clip_whenBoxContainsBoundedCell_returnsWholeCell() {
        final var box = new Box2D(new InhomogeneousPoint2D(-5.0, -5.0), new InhomogeneousPoint2D(5.0, 5.0));

        final var polygon = createSquareCell().clip(box);

        assertNotNull(polygon);
        assertEquals(SQUARE_AREA, polygon.getArea(), ABSOLUTE_ERROR);
    }

    /**
     * Checks clipping an unbounded cell.
     */
    @Test
    void clip_whenUnboundedCell_returnsFinitePolygon() {
        final var box = new Box2D(new InhomogeneousPoint2D(-3.0, -3.0), new InhomogeneousPoint2D(3.0, 3.0));

        final var polygon = createHalfPlaneCell().clip(box);

        assertNotNull(polygon);
        assertEquals(24.0, polygon.getArea(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a box not intersecting the cell produces no polygon.
     */
    @Test
    void clip_whenBoxDoesNotIntersectCell_returnsNull() {
        final var box = new Box2D(new InhomogeneousPoint2D(2.0, 2.0), new InhomogeneousPoint2D(3.0, 3.0));

        assertNull(createSquareCell().clip(box));
    }

    /**
     * Checks that a box that only touches the cell produces no polygon.
     */
    @Test
    void clip_whenBoxOnlyTouchesCell_returnsNull() {
        final var box = new Box2D(new InhomogeneousPoint2D(1.0, -1.0), new InhomogeneousPoint2D(3.0, 1.0));

        assertNull(createSquareCell().clip(box));
    }

    /**
     * Checks that a box without area produces no polygon.
     */
    @Test
    void clip_whenBoxHasNoArea_returnsNull() {
        final var box = new Box2D(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(0.0, 0.0));

        assertNull(createSquareCell().clip(box));
    }

    /**
     * Checks that a null box is rejected.
     */
    @Test
    void clip_whenBoxIsNull_throwsIllegalArgumentException() {
        final var cell = createSquareCell();

        assertThrows(IllegalArgumentException.class, () -> cell.clip(null));
    }

    /**
     * Creates the square cell of the site (0, 0), with vertices (-1, -1), (1, -1), (1, 1) and (-1, 1) and
     * neighbours located below, at the right, above and at the left.
     *
     * @return created cell.
     */
    private static VoronoiCell2D createSquareCell() {
        return new VoronoiCell2D(SITE_INDEX, new InhomogeneousPoint2D(0.0, 0.0), true, List.of(0, 1, 2, 3),
                List.of(point(-1.0, -1.0), point(1.0, -1.0), point(1.0, 1.0), point(-1.0, 1.0)),
                List.of(10, 11, 12, 13), List.of(0, 1, 2, 3),
                List.of(point(0.0, -2.0), point(2.0, 0.0), point(0.0, 2.0), point(-2.0, 0.0)), null, null);
    }

    /**
     * Creates the unbounded cell of the site (0, 0) having a single neighbour at (2, 0), which is the half-plane
     * {@code x <= 1}.
     *
     * @return created cell.
     */
    private static VoronoiCell2D createHalfPlaneCell() {
        return new VoronoiCell2D(0, new InhomogeneousPoint2D(0.0, 0.0), false, List.of(), List.of(), List.of(0),
                List.of(1), List.of(point(2.0, 0.0)), null, null);
    }

    /**
     * Creates a point.
     *
     * @param x X coordinate.
     * @param y Y coordinate.
     * @return created point.
     */
    private static Point2D point(final double x, final double y) {
        return new InhomogeneousPoint2D(x, y);
    }
}
