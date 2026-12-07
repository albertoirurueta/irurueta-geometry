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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link VoronoiEdge2D}.
 */
class VoronoiEdge2DTest {

    /**
     * Absolute error tolerated when comparing coordinates.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Length of the segment used by the tests.
     */
    private static final double LENGTH = 4.0;

    /**
     * Index of the left site used by the tests.
     */
    private static final int LEFT = 2;

    /**
     * Index of the right site used by the tests.
     */
    private static final int RIGHT = 5;

    /**
     * Index of the start vertex used by the tests.
     */
    private static final int START_VERTEX = 7;

    /**
     * Index of the end vertex used by the tests.
     */
    private static final int END_VERTEX = 9;

    /**
     * X coordinate of the anchor of rays and lines used by the tests.
     */
    private static final double ANCHOR_X = 2.0;

    /**
     * Y coordinate of the anchor of rays and lines used by the tests.
     */
    private static final double ANCHOR_Y = -1.0;

    /**
     * Checks that a segment exposes its vertices, sites, end points, direction and length.
     */
    @Test
    void constructor_whenSegment_exposesBoundedEdge() {
        final var edge = createSegment();

        assertTrue(edge.isBounded());
        assertFalse(edge.isRay());
        assertFalse(edge.isLine());
        assertEquals(START_VERTEX, edge.getStartVertexIndex());
        assertEquals(END_VERTEX, edge.getEndVertexIndex());
        assertEquals(LEFT, edge.getLeftSite());
        assertEquals(RIGHT, edge.getRightSite());
        assertEquals(0.0, edge.getStart().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, edge.getStart().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(LENGTH, edge.getEnd().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, edge.getEnd().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.0, edge.getAnchor().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(1.0, edge.getDirectionX(), ABSOLUTE_ERROR);
        assertEquals(0.0, edge.getDirectionY(), ABSOLUTE_ERROR);
        assertEquals(LENGTH, edge.getLength(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a ray leaving from a vertex has start but no end.
     */
    @Test
    void constructor_whenRayLeavingFromVertex_hasStartAndNoEnd() {
        final var edge = new VoronoiEdge2D(START_VERTEX, VoronoiEdge2D.NO_VERTEX, LEFT, RIGHT, ANCHOR_X, ANCHOR_Y,
                0.0, 1.0, 0.0, 0.0, Double.POSITIVE_INFINITY);

        assertFalse(edge.isBounded());
        assertTrue(edge.isRay());
        assertFalse(edge.isLine());
        assertEquals(ANCHOR_X, edge.getStart().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(ANCHOR_Y, edge.getStart().getInhomY(), ABSOLUTE_ERROR);
        assertNull(edge.getEnd());
        assertEquals(Double.POSITIVE_INFINITY, edge.getLength());
    }

    /**
     * Checks that a ray coming from infinity has end but no start.
     */
    @Test
    void constructor_whenRayComingFromInfinity_hasEndAndNoStart() {
        final var edge = new VoronoiEdge2D(VoronoiEdge2D.NO_VERTEX, END_VERTEX, LEFT, RIGHT, ANCHOR_X, ANCHOR_Y,
                0.0, 1.0, 0.0, 0.0, Double.POSITIVE_INFINITY);

        assertFalse(edge.isBounded());
        assertTrue(edge.isRay());
        assertFalse(edge.isLine());
        assertNull(edge.getStart());
        assertEquals(ANCHOR_X, edge.getEnd().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(ANCHOR_Y, edge.getEnd().getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a line has neither start nor end.
     */
    @Test
    void constructor_whenLine_hasNeitherStartNorEnd() {
        final var edge = new VoronoiEdge2D(VoronoiEdge2D.NO_VERTEX, VoronoiEdge2D.NO_VERTEX, LEFT, RIGHT, ANCHOR_X,
                ANCHOR_Y, 0.0, 1.0, 0.0, 0.0, Double.POSITIVE_INFINITY);

        assertFalse(edge.isBounded());
        assertFalse(edge.isRay());
        assertTrue(edge.isLine());
        assertNull(edge.getStart());
        assertNull(edge.getEnd());
        assertEquals(ANCHOR_X, edge.getAnchor().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(ANCHOR_Y, edge.getAnchor().getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that points returned by the edge are copies, so modifying them does not alter the edge.
     */
    @Test
    void getStart_whenReturnedPointIsModified_doesNotModifyEdge() {
        final var edge = createSegment();

        final var start = edge.getStart();
        assertNotNull(start);
        start.setInhomogeneousCoordinates(10.0, 10.0);

        assertEquals(0.0, edge.getStart().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, edge.getStart().getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Creates a horizontal segment from (0, 0) to ({@link #LENGTH}, 0).
     *
     * @return created edge.
     */
    private static VoronoiEdge2D createSegment() {
        return new VoronoiEdge2D(START_VERTEX, END_VERTEX, LEFT, RIGHT, 0.0, 0.0, 1.0, 0.0, LENGTH, 0.0, LENGTH);
    }
}
